#!/usr/bin/env python3
# Copyright 2026 Eaglewzw
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Run a conservative, sequential motion self-test for every reBot motor."""

from dataclasses import dataclass
import math
import sys
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import DynamicJointState, JointTolerance
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_JOINTS = [f"joint{index}" for index in range(1, 7)]
GRIPPER_JOINT = "gripper_joint1"
# These are ROS joint coordinates from the current URDF. In particular, the
# physical positive direction of joints 2 and 3 is represented by negative ROS
# positions. The mechanical <limit> tags remain the source of truth.
PHYSICAL_TO_ROS_SIGNS = [1.0, -1.0, -1.0, 1.0, 1.0, 1.0]
ARM_LIMITS = {
    "joint1": (-2.8, 2.8),
    "joint2": (-3.14, 0.0),
    "joint3": (-3.14, 0.0),
    "joint4": (-1.87, 1.57),
    "joint5": (-1.57, 1.57),
    "joint6": (-3.14, 3.14),
}
# Use the validated physical self-test stroke even though the current URDF
# exposes a wider 0.0715 m kinematic range.
GRIPPER_TEST_LIMITS = (0.0, 0.05)

ACTION_ERROR_NAMES = {
    FollowJointTrajectory.Result.SUCCESSFUL: "SUCCESSFUL",
    FollowJointTrajectory.Result.INVALID_GOAL: "INVALID_GOAL",
    FollowJointTrajectory.Result.INVALID_JOINTS: "INVALID_JOINTS",
    FollowJointTrajectory.Result.OLD_HEADER_TIMESTAMP: "OLD_HEADER_TIMESTAMP",
    FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED:
        "PATH_TOLERANCE_VIOLATED",
    FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED:
        "GOAL_TOLERANCE_VIOLATED",
}


def duration(seconds):
    """Convert finite non-negative seconds to a ROS Duration message."""
    whole = int(seconds)
    nanoseconds = int(round((seconds - whole) * 1e9))
    if nanoseconds == 1_000_000_000:
        whole += 1
        nanoseconds = 0
    return Duration(sec=whole, nanosec=nanoseconds)


@dataclass
class TestResult:
    """Measured outcome of one motor movement."""

    motor: str
    passed: bool
    commanded_displacement: float
    measured_displacement: float
    detail: str


class ArmSelfTest(Node):
    """Exercise each motor through the configured ros2_control actions."""

    def __init__(self):
        super().__init__("arm_self_test")
        self._declare_parameters()
        self._load_parameters()

        self.positions = {}
        self.position_update_monotonic = {}
        self.fault_codes = {}
        self.active_goal_handle = None
        self.results = []

        self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb,
            qos_profile_sensor_data)
        self.create_subscription(
            DynamicJointState, "/dynamic_joint_states", self._dynamic_state_cb,
            qos_profile_sensor_data)
        self.arm_client = ActionClient(
            self, FollowJointTrajectory,
            f"/{self.arm_controller}/follow_joint_trajectory")
        self.gripper_client = ActionClient(
            self, GripperCommand,
            f"/{self.gripper_controller}/gripper_cmd")

    def _declare_parameters(self):
        self.declare_parameter("arm_controller", "mit_trajectory_controller")
        self.declare_parameter("gripper_controller", "gripper_controller")
        self.declare_parameter(
            "test_deltas", [0.3, 0.3, 0.3, 0.7, 0.7, 1.57])
        self.declare_parameter(
            "initial_positions_physical", [0.0, 0.8, 0.8, 0.0, 0.0, 0.0])
        self.declare_parameter("initial_gripper_position", 0.0)
        self.declare_parameter(
            "final_positions_physical", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("final_gripper_position", 0.0)
        self.declare_parameter("gripper_test_delta", 0.05)
        self.declare_parameter("move_duration", 3.0)
        self.declare_parameter("settle_time", 0.4)
        self.declare_parameter("minimum_motion_ratio", 0.5)
        self.declare_parameter(
            "position_tolerances", [0.04, 0.12, 0.08, 0.10, 0.08, 0.10])
        self.declare_parameter("gripper_position_tolerance", 0.004)
        self.declare_parameter("limit_margin", 0.03)
        self.declare_parameter("state_timeout", 0.5)
        self.declare_parameter("startup_timeout", 15.0)
        self.declare_parameter("action_timeout", 10.0)
        self.declare_parameter("gripper_max_effort", 5.0)
        self.declare_parameter("return_to_final_on_failure", True)

    def _load_parameters(self):
        def value(name):
            return self.get_parameter(name).value

        self.arm_controller = value("arm_controller")
        self.gripper_controller = value("gripper_controller")
        self.test_deltas = [float(item) for item in value("test_deltas")]
        self.initial_positions_physical = [
            float(item) for item in value("initial_positions_physical")]
        self.initial_positions = [
            position * sign for position, sign in zip(
                self.initial_positions_physical, PHYSICAL_TO_ROS_SIGNS)
        ]
        self.initial_gripper_position = float(
            value("initial_gripper_position"))
        self.final_positions_physical = [
            float(item) for item in value("final_positions_physical")]
        self.final_positions = [
            position * sign for position, sign in zip(
                self.final_positions_physical, PHYSICAL_TO_ROS_SIGNS)
        ]
        self.final_gripper_position = float(value("final_gripper_position"))
        self.gripper_test_delta = float(value("gripper_test_delta"))
        self.move_duration = float(value("move_duration"))
        self.settle_time = float(value("settle_time"))
        self.minimum_motion_ratio = float(value("minimum_motion_ratio"))
        self.position_tolerances = [
            float(item) for item in value("position_tolerances")]
        self.gripper_position_tolerance = float(
            value("gripper_position_tolerance"))
        self.limit_margin = float(value("limit_margin"))
        self.state_timeout = float(value("state_timeout"))
        self.startup_timeout = float(value("startup_timeout"))
        self.action_timeout = float(value("action_timeout"))
        self.gripper_max_effort = float(value("gripper_max_effort"))
        self.return_to_final_on_failure = bool(
            value("return_to_final_on_failure"))
        self._validate_parameters()

    def _validate_parameters(self):
        scalars = {
            "gripper_test_delta": self.gripper_test_delta,
            "initial_gripper_position": self.initial_gripper_position,
            "final_gripper_position": self.final_gripper_position,
            "move_duration": self.move_duration,
            "settle_time": self.settle_time,
            "minimum_motion_ratio": self.minimum_motion_ratio,
            "gripper_position_tolerance": self.gripper_position_tolerance,
            "limit_margin": self.limit_margin,
            "state_timeout": self.state_timeout,
            "startup_timeout": self.startup_timeout,
            "action_timeout": self.action_timeout,
            "gripper_max_effort": self.gripper_max_effort,
        }
        vectors = (
            self.test_deltas + self.position_tolerances
            + self.initial_positions_physical + self.final_positions_physical)
        if any(not math.isfinite(number) for number in scalars.values()):
            raise ValueError("All numeric self-test parameters must be finite")
        if any(not math.isfinite(number) for number in vectors):
            raise ValueError("All numeric self-test parameters must be finite")
        if len(self.test_deltas) != len(ARM_JOINTS):
            raise ValueError("test_deltas must contain six values")
        if len(self.initial_positions_physical) != len(ARM_JOINTS):
            raise ValueError("initial_positions_physical must contain six values")
        if len(self.final_positions_physical) != len(ARM_JOINTS):
            raise ValueError("final_positions_physical must contain six values")
        if len(self.position_tolerances) != len(ARM_JOINTS):
            raise ValueError("position_tolerances must contain six values")
        if min(self.test_deltas + [self.gripper_test_delta]) <= 0.0:
            raise ValueError("Test deltas must be positive")
        if self.move_duration < 1.0:
            raise ValueError("move_duration must be at least 1.0 second")
        if self.settle_time < 0.0:
            raise ValueError("settle_time must be non-negative")
        if min(
                *self.position_tolerances, self.gripper_position_tolerance,
                self.limit_margin, self.gripper_max_effort) <= 0.0:
            raise ValueError(
                "Tolerances, limit_margin, and gripper_max_effort "
                "must be positive")
        if min(
                self.state_timeout, self.startup_timeout,
                self.action_timeout) <= 0.0:
            raise ValueError("Timeouts must be positive")
        if not 0.0 < self.minimum_motion_ratio <= 1.0:
            raise ValueError("minimum_motion_ratio must be in (0, 1]")
        for joint, target in zip(ARM_JOINTS, self.initial_positions):
            lower, upper = ARM_LIMITS[joint]
            if not lower <= target <= upper:
                raise ValueError(
                    f"Initial target for {joint} is outside ROS limits "
                    f"[{lower}, {upper}]")
        for joint, target in zip(ARM_JOINTS, self.final_positions):
            lower, upper = ARM_LIMITS[joint]
            if not lower <= target <= upper:
                raise ValueError(
                    f"Final target for {joint} is outside ROS limits "
                    f"[{lower}, {upper}]")
        if not GRIPPER_TEST_LIMITS[0] <= self.initial_gripper_position <= \
                GRIPPER_TEST_LIMITS[1]:
            raise ValueError(
                "initial_gripper_position is outside self-test limits")
        if not GRIPPER_TEST_LIMITS[0] <= self.final_gripper_position <= \
                GRIPPER_TEST_LIMITS[1]:
            raise ValueError(
                "final_gripper_position is outside self-test limits")

    def _joint_state_cb(self, msg):
        now = time.monotonic()
        for name, position in zip(msg.name, msg.position):
            if name in ARM_JOINTS + [GRIPPER_JOINT] and math.isfinite(position):
                self.positions[name] = position
                self.position_update_monotonic[name] = now

    def _dynamic_state_cb(self, msg):
        for joint, values in zip(msg.joint_names, msg.interface_values):
            interfaces = dict(zip(values.interface_names, values.values))
            fault = interfaces.get("fault_code")
            if fault is not None and math.isfinite(fault):
                self.fault_codes[joint] = int(round(fault))

    def _spin_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._raise_on_fault()
            if predicate():
                return
        raise RuntimeError(f"Timed out while {description}")

    def _raise_on_fault(self):
        active = {
            joint: code for joint, code in self.fault_codes.items()
            if code >= 0x8
        }
        if active:
            detail = ", ".join(
                f"{joint}=0x{code:X}" for joint, code in sorted(active.items()))
            raise RuntimeError(f"Motor fault reported: {detail}")

    def _require_fresh_state(self, required_joints):
        missing = [joint for joint in required_joints if joint not in self.positions]
        if missing:
            raise RuntimeError(f"Missing joint state: {', '.join(missing)}")
        now = time.monotonic()
        stale = [
            joint for joint in required_joints
            if now - self.position_update_monotonic[joint] > self.state_timeout
        ]
        if stale:
            raise RuntimeError(f"Stale joint state: {', '.join(stale)}")

    def _wait_for_system(self):
        required = ARM_JOINTS + [GRIPPER_JOINT]
        self.get_logger().info("Waiting for complete joint state and action servers")
        self._spin_until(
            lambda: all(joint in self.positions for joint in required),
            self.startup_timeout, "waiting for complete /joint_states")
        if not self.arm_client.wait_for_server(timeout_sec=self.startup_timeout):
            raise RuntimeError(
                f"Action server for '{self.arm_controller}' is unavailable")
        if not self.gripper_client.wait_for_server(timeout_sec=self.startup_timeout):
            raise RuntimeError(
                f"Action server for '{self.gripper_controller}' is unavailable")
        self._require_fresh_state(required)

    @staticmethod
    def _inward_target(
            position, delta, limits, margin, preferred_direction=1.0):
        lower, upper = limits
        safe_lower = lower + margin
        safe_upper = upper - margin
        if safe_lower >= safe_upper:
            raise RuntimeError("Configured limit margin leaves no motion range")
        preferred = position + math.copysign(delta, preferred_direction)
        fallback = position - math.copysign(delta, preferred_direction)
        if safe_lower <= preferred <= safe_upper:
            return preferred
        if safe_lower <= fallback <= safe_upper:
            return fallback
        candidates = [
            max(safe_lower, position - delta),
            min(safe_upper, position + delta),
        ]
        target = max(candidates, key=lambda candidate: abs(candidate - position))
        if abs(target - position) <= 1e-6:
            raise RuntimeError(
                f"No test motion from {position:.4f} fits limits "
                f"[{lower:.4f}, {upper:.4f}]")
        return target

    def _arm_goal(self, target, move_duration=None):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = list(target)
        point.velocities = [0.0] * len(ARM_JOINTS)
        point.time_from_start = duration(move_duration or self.move_duration)
        goal.trajectory.points = [point]
        goal.goal_tolerance = [
            JointTolerance(name=joint, position=tolerance)
            for joint, tolerance in zip(
                ARM_JOINTS, self.position_tolerances)
        ]
        return goal

    @staticmethod
    def _action_result_detail(wrapped):
        result = wrapped.result
        error_code = getattr(result, "error_code", None)
        error_string = getattr(result, "error_string", "")
        fields = [f"action_status={wrapped.status}"]
        if error_code is not None:
            error_name = ACTION_ERROR_NAMES.get(error_code, "UNKNOWN")
            fields.append(f"error_code={error_code} ({error_name})")
        if error_string:
            fields.append(f"error_string='{error_string}'")
        return ", ".join(fields)

    def _execute_goal(self, client, goal, label):
        send_future = client.send_goal_async(goal)
        self._spin_until(send_future.done, self.action_timeout, f"sending {label}")
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{label} goal was rejected")

        self.active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        try:
            self._spin_until(
                result_future.done, self.action_timeout,
                f"waiting for {label} result")
        except RuntimeError:
            self._cancel_active_goal()
            raise
        finally:
            self.active_goal_handle = None

        wrapped = result_future.result()
        if wrapped is None:
            raise RuntimeError(f"{label} returned no result")
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(
                f"{label} reported failure: "
                f"{self._action_result_detail(wrapped)}")
        return wrapped

    def _settle(self):
        deadline = time.monotonic() + self.settle_time
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._raise_on_fault()

    def _test_arm_joint(self, joint, baseline):
        index = ARM_JOINTS.index(joint)
        start = self.positions[joint]
        target = list(baseline)
        target[index] = self._inward_target(
            start, self.test_deltas[index], ARM_LIMITS[joint],
            self.limit_margin, PHYSICAL_TO_ROS_SIGNS[index])
        commanded = abs(target[index] - start)
        self.get_logger().info(
            f"Testing {joint}: {start:.4f} -> {target[index]:.4f} rad")
        action_result = self._execute_goal(
            self.arm_client, self._arm_goal(target), f"{joint} test")
        self._settle()
        self._require_fresh_state(ARM_JOINTS)
        actual = self.positions[joint]
        measured = abs(actual - start)
        target_error = abs(actual - target[index])
        passed = (
            action_result.status == GoalStatus.STATUS_SUCCEEDED
            and measured >= commanded * self.minimum_motion_ratio
            and target_error <= self.position_tolerances[index])
        detail = (
            f"target_error={target_error:.4f} rad, "
            f"tolerance={self.position_tolerances[index]:.4f} rad, "
            f"required_motion={commanded * self.minimum_motion_ratio:.4f} rad, "
            f"{self._action_result_detail(action_result)}")
        self.results.append(TestResult(
            joint, passed, commanded, measured, detail))
        if not passed:
            raise RuntimeError(
                f"{joint} motion verification failed: measured={measured:.4f}, "
                f"{detail}")

        return_result = self._execute_goal(
            self.arm_client, self._arm_goal(baseline),
            f"{joint} baseline return")
        self._settle()
        self._require_fresh_state(ARM_JOINTS)
        return_errors = [
            abs(self.positions[name] - expected)
            for name, expected in zip(ARM_JOINTS, baseline)
        ]
        outside = [
            f"{name}={error:.4f}"
            for name, error, tolerance in zip(
                ARM_JOINTS, return_errors, self.position_tolerances)
            if error > tolerance
        ]
        if outside:
            raise RuntimeError(
                f"{joint} did not return to its starting pose: "
                f"{', '.join(outside)}; "
                f"{self._action_result_detail(return_result)}")
        if return_result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(
                f"{joint} return action aborted, but measured starting pose "
                "is within tolerance")

    def _test_gripper(self):
        self._require_fresh_state([GRIPPER_JOINT])
        start = self.positions[GRIPPER_JOINT]
        target = self._inward_target(
            start, self.gripper_test_delta, GRIPPER_TEST_LIMITS, 0.0)
        commanded = abs(target - start)
        self.get_logger().info(
            f"Testing {GRIPPER_JOINT}: {start:.4f} -> {target:.4f} m")
        goal = GripperCommand.Goal()
        goal.command.position = target
        goal.command.max_effort = self.gripper_max_effort
        action_result = self._execute_goal(
            self.gripper_client, goal, "gripper test")
        self._settle()
        self._require_fresh_state([GRIPPER_JOINT])
        actual = self.positions[GRIPPER_JOINT]
        measured = abs(actual - start)
        target_error = abs(actual - target)
        passed = (
            action_result.status == GoalStatus.STATUS_SUCCEEDED
            and measured >= commanded * self.minimum_motion_ratio
            and target_error <= self.gripper_position_tolerance
            and not action_result.result.stalled)
        detail = (
            f"target_error={target_error:.4f} m, "
            f"tolerance={self.gripper_position_tolerance:.4f} m, "
            f"stalled={action_result.result.stalled}, "
            f"{self._action_result_detail(action_result)}")
        self.results.append(TestResult(
            GRIPPER_JOINT, passed, commanded, measured, detail))
        if not passed:
            raise RuntimeError(
                f"Gripper motion verification failed: measured={measured:.4f}, "
                f"{detail}")

    def _move_and_verify_pose(
            self, arm_target, gripper_target, pose_label):
        self.get_logger().warn(
            f"Moving the arm and gripper to the {pose_label}")
        action_errors = []
        arm_result = None
        try:
            arm_result = self._execute_goal(
                self.arm_client, self._arm_goal(arm_target),
                f"arm {pose_label}")
        except RuntimeError as exc:
            action_errors.append(f"arm action: {exc}")
        gripper_goal = GripperCommand.Goal()
        gripper_goal.command.position = gripper_target
        gripper_goal.command.max_effort = self.gripper_max_effort
        gripper_result = None
        try:
            gripper_result = self._execute_goal(
                self.gripper_client, gripper_goal, f"gripper {pose_label}")
        except RuntimeError as exc:
            action_errors.append(f"gripper action: {exc}")
        self._settle()
        self._require_fresh_state(ARM_JOINTS + [GRIPPER_JOINT])
        errors = [
            abs(self.positions[joint] - target)
            for joint, target in zip(ARM_JOINTS, arm_target)
        ]
        outside = [
            f"{joint}={error:.4f} rad"
            for joint, error, tolerance in zip(
                ARM_JOINTS, errors, self.position_tolerances)
            if error > tolerance
        ]
        gripper_error = abs(
            self.positions[GRIPPER_JOINT] - gripper_target)
        if gripper_error > self.gripper_position_tolerance:
            outside.append(f"{GRIPPER_JOINT}={gripper_error:.4f} m")
        if outside:
            details = action_errors + outside
            if arm_result is not None:
                details.append(self._action_result_detail(arm_result))
            if gripper_result is not None:
                details.append(self._action_result_detail(gripper_result))
            raise RuntimeError(
                f"{pose_label.capitalize()} verification failed: "
                + "; ".join(details))
        if action_errors or any(
                result is not None
                and result.status != GoalStatus.STATUS_SUCCEEDED
                for result in [arm_result, gripper_result]):
            self.get_logger().warn(
                "A return action reported failure, but every motor is "
                f"measured within {pose_label} tolerance")
        self.get_logger().info(
            f"{pose_label.capitalize()} restored: maximum arm error="
            f"{max(errors):.4f} rad, gripper error={gripper_error:.4f} m")

    def _move_to_configured_initial_pose(self):
        physical_summary = ", ".join(
            f"{joint}={position:.4f}"
            for joint, position in zip(
                ARM_JOINTS, self.initial_positions_physical))
        ros_summary = ", ".join(
            f"{joint}={position:.4f}"
            for joint, position in zip(ARM_JOINTS, self.initial_positions))
        self.get_logger().warn(
            f"Moving to configured physical initial pose: {physical_summary}")
        self.get_logger().info(f"ROS controller target: {ros_summary}")
        self._move_and_verify_pose(
            self.initial_positions, self.initial_gripper_position,
            "initial pose")

    def _cancel_active_goal(self):
        if self.active_goal_handle is None:
            return
        future = self.active_goal_handle.cancel_goal_async()
        deadline = time.monotonic() + 2.0
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _log_summary(self):
        self.get_logger().info("Self-test summary")
        for result in self.results:
            state = "PASS" if result.passed else "FAIL"
            self.get_logger().info(
                f"{result.motor:<16} {state} commanded="
                f"{result.commanded_displacement:.4f} measured="
                f"{result.measured_displacement:.4f} {result.detail}")

    def run(self):
        """Move to the test pose, self-test, and finish at the final pose."""
        self._wait_for_system()
        baseline = list(self.initial_positions)
        try:
            self._move_to_configured_initial_pose()
        except (RuntimeError, KeyboardInterrupt) as exc:
            self.get_logger().error(f"Failed to reach initial pose: {exc}")
            self._cancel_active_goal()
            if self.return_to_final_on_failure:
                try:
                    self._move_and_verify_pose(
                        self.final_positions, self.final_gripper_position,
                        "final pose")
                except (RuntimeError, KeyboardInterrupt) as return_exc:
                    self.get_logger().error(
                        f"Final-pose return failed: {return_exc}")
                    self._cancel_active_goal()
            raise RuntimeError(str(exc))
        self.get_logger().warn(
            "Self-test is starting; keep the robot workspace clear")
        failure = None
        try:
            for joint in ARM_JOINTS:
                self._require_fresh_state(ARM_JOINTS)
                self._test_arm_joint(joint, baseline)
            self._test_gripper()
        except (RuntimeError, KeyboardInterrupt) as exc:
            failure = exc
            self.get_logger().error(f"Self-test interrupted: {exc}")
            self._cancel_active_goal()

        return_error = None
        if failure is None or self.return_to_final_on_failure:
            try:
                self._move_and_verify_pose(
                    self.final_positions, self.final_gripper_position,
                    "final pose")
            except (RuntimeError, KeyboardInterrupt) as exc:
                return_error = exc
                self.get_logger().error(f"Return-to-final failed: {exc}")
                self._cancel_active_goal()

        self._log_summary()
        if failure is not None:
            raise RuntimeError(str(failure))
        if return_error is not None:
            raise RuntimeError(str(return_error))
        self.get_logger().info(
            "All seven motor tests passed; robot is at its final pose")


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 1
    try:
        node = ArmSelfTest()
        node.run()
        exit_code = 0
    except (KeyboardInterrupt, RuntimeError, ValueError) as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f"arm_self_test: {exc}", file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
