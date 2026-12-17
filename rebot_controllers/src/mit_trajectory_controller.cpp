// Copyright 2026 reBot ros2_control contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "rebot_controllers/mit_trajectory_controller.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"

namespace rebot_controllers
{
namespace
{

bool valid_tolerance(
  const control_msgs::msg::JointTolerance & tolerance,
  const std::vector<std::string> & joints)
{
  return std::find(joints.begin(), joints.end(), tolerance.name) != joints.end() &&
         (tolerance.position == -1.0 || tolerance.position >= 0.0) &&
         tolerance.velocity == 0.0 &&
         tolerance.acceleration == 0.0;
}

std::vector<double> resolve_position_tolerances(
  const std::vector<control_msgs::msg::JointTolerance> & requested,
  const std::vector<std::string> & joints,
  const std::vector<double> & defaults)
{
  std::vector<double> resolved = defaults.size() == joints.size() ?
    defaults : std::vector<double>(joints.size(), 0.0);
  for (const auto & tolerance : requested) {
    const auto it = std::find(joints.begin(), joints.end(), tolerance.name);
    const auto index = static_cast<size_t>(std::distance(joints.begin(), it));
    if (tolerance.position == -1.0) {
      resolved[index] = 0.0;
    } else if (tolerance.position > 0.0) {
      resolved[index] = tolerance.position;
    }
  }
  return resolved;
}

}  // namespace

controller_interface::CallbackReturn MitTrajectoryController::on_init()
{
  try {
    param_listener_ = std::make_shared<mit_trajectory_controller::ParamListener>(get_node());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
MitTrajectoryController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
    mit_command_interface_names(params_.joints)};
}

controller_interface::InterfaceConfiguration
MitTrajectoryController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
    pos_vel_state_interface_names(params_.joints)};
}

controller_interface::CallbackReturn MitTrajectoryController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = param_listener_->get_params();
  const size_t n = params_.joints.size();
  if (n == 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "'joints' parameter is empty");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (params_.kp.size() != n || params_.kd.size() != n) {
    RCLCPP_ERROR(get_node()->get_logger(), "'kp' and 'kd' must have one entry per joint");
    return controller_interface::CallbackReturn::ERROR;
  }

  use_gravity_ff_ = params_.use_gravity_ff;
  if (use_gravity_ff_) {
    if (params_.rated_torques.size() != n) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "'rated_torques' must have one entry per joint when use_gravity_ff is true");
      return controller_interface::CallbackReturn::ERROR;
    }
    std::string urdf = params_.robot_description;
#ifdef REBOT_HAS_GET_ROBOT_DESCRIPTION
    if (urdf.empty()) {urdf = get_robot_description();}
#endif
    if (urdf.empty()) {urdf = fetch_robot_description(params_.robot_description_timeout);}
    std::array<double, 3> payload_com{0.0, 0.0, 0.0};
    if (params_.payload_com.size() == 3) {
      payload_com = {params_.payload_com[0], params_.payload_com[1], params_.payload_com[2]};
    }
    std::string error;
    if (urdf.empty() ||
      !gravity_.init(
        urdf, params_.base_link, params_.tip_link, params_.joints, error,
        params_.payload_mass, payload_com))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Gravity feed-forward unavailable (%s); disabling it.",
        urdf.empty() ? "no URDF" : error.c_str());
      use_gravity_ff_ = false;
    }
  }

  q_ref_.assign(n, 0.0);
  qd_ref_.assign(n, 0.0);
  qdd_ref_.assign(n, 0.0);
  q_.assign(n, 0.0);
  qd_.assign(n, 0.0);
  g_tau_.assign(n, 0.0);
  hold_position_.assign(n, 0.0);
  start_position_.assign(n, 0.0);
  start_velocity_.assign(n, 0.0);
  start_acceleration_.assign(n, 0.0);
  zero_reference_.assign(n, 0.0);

  action_server_ = rclcpp_action::create_server<FollowJTraj>(
    get_node(), std::string(get_node()->get_name()) + "/follow_joint_trajectory",
    [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const FollowJTraj::Goal> goal) {
      return goal_callback(uuid, goal);
    },
    [this](const std::shared_ptr<GoalHandle> goal_handle) {return cancel_callback(goal_handle);},
    [this](std::shared_ptr<GoalHandle> goal_handle) {accepted_callback(goal_handle);});

  return controller_interface::CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse MitTrajectoryController::goal_callback(
  const rclcpp_action::GoalUUID & /*uuid*/, std::shared_ptr<const FollowJTraj::Goal> goal)
{
  if (get_node()->get_current_state().id() !=
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    RCLCPP_WARN(get_node()->get_logger(), "Rejecting goal: controller is not active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  const auto & traj = goal->trajectory;
  if (traj.points.empty()) {
    RCLCPP_WARN(get_node()->get_logger(), "Rejecting goal: empty trajectory");
    return rclcpp_action::GoalResponse::REJECT;
  }
  // Every controlled joint must be present; partial goals are not accepted.
  for (const auto & joint : params_.joints) {
    if (std::find(traj.joint_names.begin(), traj.joint_names.end(), joint) ==
      traj.joint_names.end())
    {
      RCLCPP_WARN(
        get_node()->get_logger(), "Rejecting goal: joint '%s' missing", joint.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
  }
  double last_t = -1.0;
  bool trajectory_has_velocities = false;
  bool trajectory_has_accelerations = false;
  for (size_t point_index = 0; point_index < traj.points.size(); ++point_index) {
    const auto & point = traj.points[point_index];
    const double t =
      rclcpp::Duration(point.time_from_start).seconds();
    const size_t joint_count = traj.joint_names.size();
    const bool has_velocities = point.velocities.size() == joint_count;
    const bool has_accelerations = point.accelerations.size() == joint_count;
    const bool valid_velocities = point.velocities.empty() || has_velocities;
    const bool valid_accelerations = point.accelerations.empty() || has_accelerations;
    if (point_index == 0) {
      trajectory_has_velocities = has_velocities;
      trajectory_has_accelerations = has_accelerations;
    }
    const bool inconsistent_derivatives =
      has_velocities != trajectory_has_velocities ||
      has_accelerations != trajectory_has_accelerations;
    if (t <= last_t || point.positions.size() != joint_count || !valid_velocities ||
      !valid_accelerations || (has_accelerations && !has_velocities) || inconsistent_derivatives)
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Rejecting goal: invalid time_from_start or inconsistent derivative array sizes");
      return rclcpp_action::GoalResponse::REJECT;
    }
    last_t = t;
  }
  for (const auto & tolerance : goal->path_tolerance) {
    if (!valid_tolerance(tolerance, params_.joints)) {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Rejecting goal: invalid or unsupported path tolerance for joint '%s'",
        tolerance.name.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
  }
  for (const auto & tolerance : goal->goal_tolerance) {
    if (!valid_tolerance(tolerance, params_.joints)) {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Rejecting goal: invalid or unsupported goal tolerance for joint '%s'",
        tolerance.name.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
  }
  if (!goal->component_path_tolerance.empty() ||
    !goal->component_goal_tolerance.empty())
  {
    RCLCPP_WARN(get_node()->get_logger(), "Rejecting goal: component tolerances unsupported");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (rclcpp::Duration(goal->goal_time_tolerance).seconds() < 0.0) {
    RCLCPP_WARN(get_node()->get_logger(), "Rejecting goal: negative goal time tolerance");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MitTrajectoryController::cancel_callback(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  if (rt_active_goal_ && rt_active_goal_->gh_ == goal_handle) {
    // Result delivery is non-RT, while update() captures the measured pose and
    // applies the hold. Publish the request before replacing the trajectory so
    // update() can never fall through to an activation-time hold reference.
    hold_requested_.store(true, std::memory_order_release);
    auto hold = std::make_shared<ActiveTrajectory>();
    trajectory_buffer_.writeFromNonRT(hold);
    auto result = std::make_shared<FollowJTraj::Result>();
    result->error_code = FollowJTraj::Result::SUCCESSFUL;
    result->error_string = "Trajectory canceled; holding measured position";
    rt_active_goal_->setCanceled(result);
    rt_active_goal_.reset();
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MitTrajectoryController::accepted_callback(std::shared_ptr<GoalHandle> goal_handle)
{
  // Non-RT: reorder the trajectory into controller joint order.
  const auto goal = goal_handle->get_goal();
  const auto & traj = goal->trajectory;
  const size_t n = params_.joints.size();

  std::vector<size_t> index_map(n, 0);
  for (size_t i = 0; i < n; ++i) {
    const auto it = std::find(
      traj.joint_names.begin(), traj.joint_names.end(),
      params_.joints[i]);
    index_map[i] = static_cast<size_t>(std::distance(traj.joint_names.begin(), it));
  }

  std::vector<TrajectoryPoint> points;
  points.reserve(traj.points.size());
  for (const auto & src : traj.points) {
    TrajectoryPoint dst;
    dst.time_from_start = rclcpp::Duration(src.time_from_start).seconds();
    dst.positions.resize(n);
    const bool has_vel = src.velocities.size() == traj.joint_names.size();
    const bool has_acc = src.accelerations.size() == traj.joint_names.size();
    if (has_vel) {dst.velocities.resize(n);}
    if (has_acc) {dst.accelerations.resize(n);}
    for (size_t i = 0; i < n; ++i) {
      dst.positions[i] = src.positions[index_map[i]];
      if (has_vel) {dst.velocities[i] = src.velocities[index_map[i]];}
      if (has_acc) {dst.accelerations[i] = src.accelerations[index_map[i]];}
    }
    points.push_back(std::move(dst));
  }

  // Preempt any previous goal.
  if (rt_active_goal_) {
    auto result = std::make_shared<FollowJTraj::Result>();
    result->error_code = FollowJTraj::Result::INVALID_GOAL;
    result->error_string = "Preempted by a new goal";
    rt_active_goal_->setAborted(result);
  }

  auto active = std::make_shared<ActiveTrajectory>();
  active->trajectory = Trajectory(std::move(points), n);
  active->goal_handle = std::make_shared<RealtimeGoalHandle>(goal_handle);
  active->path_tolerance = resolve_position_tolerances(
    goal->path_tolerance, params_.joints, params_.path_tolerance);
  active->goal_tolerance = resolve_position_tolerances(
    goal->goal_tolerance, params_.joints, params_.goal_tolerance);
  const double requested_goal_time =
    rclcpp::Duration(goal->goal_time_tolerance).seconds();
  active->goal_time_tolerance = requested_goal_time > 0.0 ?
    requested_goal_time : params_.goal_time_tolerance;
  // Preallocate feedback so update() only copies into existing storage.
  auto & fb = active->goal_handle->preallocated_feedback_;
  fb->joint_names = params_.joints;
  fb->desired.positions.resize(n);
  fb->desired.velocities.resize(n);
  fb->desired.accelerations.resize(n);
  fb->actual.positions.resize(n);
  fb->actual.velocities.resize(n);
  fb->actual.effort.resize(n);
  // Mark the realtime handle as executing — without this every later
  // setSucceeded/setAborted call is silently ignored.
  active->goal_handle->execute();
  rt_active_goal_ = active->goal_handle;
  trajectory_buffer_.writeFromNonRT(active);

  // Keep this goal's non-RT pump alive through cancel/preemption. The active
  // pointer may be reset before setCanceled()/setAborted() is delivered.
  const auto goal_rt = active->goal_handle;
  goal_handle_timer_ = get_node()->create_wall_timer(
    std::chrono::milliseconds(50), [goal_rt]() {goal_rt->runNonRealtime();});
}

controller_interface::CallbackReturn MitTrajectoryController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!command_handles_.assign(command_interfaces_, params_.joints) ||
    !state_handles_.assign(state_interfaces_, params_.joints))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to order command/state interfaces");
    return controller_interface::CallbackReturn::ERROR;
  }
  // Hold the current position until a goal arrives (no power-on jump).
  for (size_t i = 0; i < params_.joints.size(); ++i) {
    hold_position_[i] = state_handles_.position[i].get().get_value();
  }
  holding_ = true;
  trajectory_buffer_.reset();
  hold_requested_.store(false, std::memory_order_release);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MitTrajectoryController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (rt_active_goal_) {
    auto result = std::make_shared<FollowJTraj::Result>();
    result->error_code = FollowJTraj::Result::INVALID_GOAL;
    result->error_string = "Controller deactivated";
    rt_active_goal_->setAborted(result);
    rt_active_goal_.reset();
  }
  goal_handle_timer_.reset();
  command_handles_.write_safe_defaults();
  command_handles_.release();
  state_handles_.release();
  return controller_interface::CallbackReturn::SUCCESS;
}

void MitTrajectoryController::hold_current_position()
{
  for (size_t i = 0; i < params_.joints.size(); ++i) {
    hold_position_[i] = state_handles_.position[i].get().get_value();
  }
  holding_ = true;
}

const std::vector<double> & MitTrajectoryController::select_trajectory_start_reference(
  bool holding, const std::vector<double> & hold_position,
  const std::vector<double> & commanded_position)
{
  return holding ? hold_position : commanded_position;
}

controller_interface::return_type MitTrajectoryController::update(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (param_listener_->is_old(params_)) {
    // Only scalar/gain fields are hot-swappable; joints are fixed after
    // configure. get_params() copies, which is acceptable at 100 Hz.
    params_ = param_listener_->get_params();
  }
  const size_t n = params_.joints.size();

  for (size_t i = 0; i < n; ++i) {
    q_[i] = state_handles_.position[i].get().get_value();
    qd_[i] = state_handles_.velocity[i].get().get_value();
  }

  if (hold_requested_.exchange(false, std::memory_order_acq_rel)) {
    hold_current_position();
  }

  auto active_ptr = *trajectory_buffer_.readFromRT();
  const bool has_traj = active_ptr && !active_ptr->trajectory.empty();

  if (has_traj) {
    auto & active = *active_ptr;
    if (!active.started) {
      active.start_time = time;
      active.started = true;
      sample_hint_ = 0;
      // Continue from the command that was active before this goal. Starting
      // from measured q would momentarily discard the tracking-error torque and
      // make a loaded joint sag whenever a new goal is accepted.
      const auto & start_reference = select_trajectory_start_reference(
        holding_, hold_position_, q_ref_);
      for (size_t i = 0; i < n; ++i) {
        start_position_[i] = start_reference[i];
        start_velocity_[i] = holding_ ? 0.0 : qd_ref_[i];
        start_acceleration_[i] = holding_ ? 0.0 : qdd_ref_[i];
      }
      holding_ = false;
    }
    const double t = (time - active.start_time).seconds();
    const auto & first = active.trajectory.points().front();
    if (t < first.time_from_start) {
      const auto & target_velocity =
        first.velocities.empty() ? zero_reference_ : first.velocities;
      const auto & target_acceleration =
        first.accelerations.empty() ? zero_reference_ : first.accelerations;
      sample_quintic_segment(
        start_position_, start_velocity_, start_acceleration_, first.positions,
        target_velocity, target_acceleration, t, first.time_from_start,
        q_ref_, qd_ref_, qdd_ref_);
    } else {
      active.trajectory.sample(t, q_ref_, qd_ref_, sample_hint_, &qdd_ref_);
    }

    const bool past_end = t >= active.trajectory.duration();
    auto & goal = active.goal_handle;

    // Path tolerance (during execution only). Note: goal-handle result
    // methods are RT-safe (deferred to the non-RT timer); the trajectory
    // buffer is never written from this thread — `holding_` overrides the
    // sampled reference instead.
    if (!holding_ && !past_end && active.path_tolerance.size() == n) {
      for (size_t i = 0; i < n; ++i) {
        const double tol = active.path_tolerance[i];
        if (tol > 0.0 && std::abs(q_[i] - q_ref_[i]) > tol) {
          if (goal) {
            auto result = std::make_shared<FollowJTraj::Result>();
            result->error_code = FollowJTraj::Result::PATH_TOLERANCE_VIOLATED;
            char detail[192];
            std::snprintf(
              detail, sizeof(detail),
              "Joint '%s' path error %.6f rad exceeds tolerance %.6f rad",
              params_.joints[i].c_str(), std::abs(q_[i] - q_ref_[i]), tol);
            result->error_string = detail;
            goal->setAborted(result);
            active.goal_handle.reset();
          }
          hold_current_position();
          break;
        }
      }
    }

    if (!holding_ && past_end) {
      // Do not declare success on a single noisy sample inside tolerance.
      // Every joint must stay inside the goal window for goal_settle_time.
      bool within_goal = true;
      size_t worst_joint = 0;
      double worst_error = 0.0;
      double worst_ratio = 0.0;
      if (active.goal_tolerance.size() == n) {
        for (size_t i = 0; i < n; ++i) {
          const double tol = active.goal_tolerance[i];
          const double error = std::abs(q_[i] - q_ref_[i]);
          const double ratio = tol > 0.0 ? error / tol : 0.0;
          if (ratio > worst_ratio) {
            worst_error = error;
            worst_joint = i;
            worst_ratio = ratio;
          }
          if (tol > 0.0 && error > tol) {within_goal = false;}
        }
      }
      bool goal_succeeded = false;
      if (within_goal) {
        if (!active.within_goal_window) {
          active.within_goal_since = time;
          active.within_goal_window = true;
        }
        if ((time - active.within_goal_since).seconds() >= params_.goal_settle_time) {
          if (goal) {
            auto result = std::make_shared<FollowJTraj::Result>();
            result->error_code = FollowJTraj::Result::SUCCESSFUL;
            goal->setSucceeded(result);
            active.goal_handle.reset();
          }
          for (size_t i = 0; i < n; ++i) {
            hold_position_[i] = q_ref_[i];
          }
          holding_ = true;
          goal_succeeded = true;
        }
      } else {
        active.within_goal_window = false;
      }
      if (!goal_succeeded &&
        active.goal_time_tolerance > 0.0 &&
        t > active.trajectory.duration() + active.goal_time_tolerance)
      {
        if (goal) {
          auto result = std::make_shared<FollowJTraj::Result>();
          result->error_code = FollowJTraj::Result::GOAL_TOLERANCE_VIOLATED;
          char detail[192];
          const double tolerance = active.goal_tolerance.size() == n ?
            active.goal_tolerance[worst_joint] : 0.0;
          std::snprintf(
            detail, sizeof(detail),
            "Joint '%s' goal error %.6f rad exceeds tolerance %.6f rad after %.3f s",
            params_.joints[worst_joint].c_str(), worst_error, tolerance,
            active.goal_time_tolerance);
          result->error_string = detail;
          goal->setAborted(result);
          active.goal_handle.reset();
        }
        for (size_t i = 0; i < n; ++i) {
          hold_position_[i] = q_ref_[i];
        }
        holding_ = true;
      }
    }

    // Feedback (published by the non-RT timer; storage preallocated).
    if (goal) {
      auto & fb = goal->preallocated_feedback_;
      fb->header.stamp = time;
      std::copy(q_ref_.begin(), q_ref_.end(), fb->desired.positions.begin());
      std::copy(qd_ref_.begin(), qd_ref_.end(), fb->desired.velocities.begin());
      std::copy(qdd_ref_.begin(), qdd_ref_.end(), fb->desired.accelerations.begin());
      std::copy(q_.begin(), q_.end(), fb->actual.positions.begin());
      std::copy(qd_.begin(), qd_.end(), fb->actual.velocities.begin());
      for (size_t i = 0; i < n; ++i) {
        fb->actual.effort[i] = state_handles_.effort[i].get().get_value();
      }
      goal->setFeedback(fb);
    }
  }

  if (holding_ || !has_traj) {
    for (size_t i = 0; i < n; ++i) {
      q_ref_[i] = hold_position_[i];
      qd_ref_[i] = 0.0;
      qdd_ref_[i] = 0.0;
    }
  }

  if (use_gravity_ff_) {
    gravity_.compute(q_, g_tau_);
  }

  for (size_t i = 0; i < n; ++i) {
    double tau = 0.0;
    if (use_gravity_ff_) {
      const double limit = params_.torque_limit_ratio * params_.rated_torques[i];
      tau = std::clamp(params_.gravity_scale * g_tau_[i], -limit, limit);
    }
    command_handles_.position[i].get().set_value(q_ref_[i]);
    command_handles_.velocity[i].get().set_value(qd_ref_[i]);
    command_handles_.kp[i].get().set_value(params_.kp[i]);
    command_handles_.kd[i].get().set_value(params_.kd[i]);
    command_handles_.effort[i].get().set_value(tau);
  }
  return controller_interface::return_type::OK;
}

}  // namespace rebot_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  rebot_controllers::MitTrajectoryController, controller_interface::ControllerInterface)
