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

#include <gtest/gtest.h>

#include <vector>

#include "rebot_controllers/trajectory.hpp"

using rebot_controllers::Trajectory;
using rebot_controllers::TrajectoryPoint;
using rebot_controllers::sample_quintic_ramp;
using rebot_controllers::sample_quintic_segment;

namespace
{

Trajectory make_linear()
{
  std::vector<TrajectoryPoint> points(2);
  points[0].time_from_start = 0.0;
  points[0].positions = {0.0, 1.0};
  points[1].time_from_start = 2.0;
  points[1].positions = {2.0, -1.0};
  return Trajectory(std::move(points), 2);
}

Trajectory make_cubic()
{
  // Single segment 0..1 s from q=0,v=0 to q=1,v=0 (classic smooth step).
  std::vector<TrajectoryPoint> points(2);
  points[0].time_from_start = 0.0;
  points[0].positions = {0.0};
  points[0].velocities = {0.0};
  points[1].time_from_start = 1.0;
  points[1].positions = {1.0};
  points[1].velocities = {0.0};
  return Trajectory(std::move(points), 1);
}

Trajectory make_quintic()
{
  std::vector<TrajectoryPoint> points(3);
  points[0].time_from_start = 0.0;
  points[0].positions = {0.0};
  points[0].velocities = {0.0};
  points[0].accelerations = {0.0};
  points[1].time_from_start = 1.0;
  points[1].positions = {1.0};
  points[1].velocities = {0.4};
  points[1].accelerations = {-0.2};
  points[2].time_from_start = 2.5;
  points[2].positions = {1.5};
  points[2].velocities = {0.0};
  points[2].accelerations = {0.0};
  return Trajectory(std::move(points), 1);
}

}  // namespace

TEST(Trajectory, LinearInterpolationMidpointAndEndpoints)
{
  const auto traj = make_linear();
  std::vector<double> q(2), qd(2);
  size_t hint = 0;

  traj.sample(0.0, q, qd, hint);
  EXPECT_DOUBLE_EQ(q[0], 0.0);
  EXPECT_DOUBLE_EQ(q[1], 1.0);

  traj.sample(1.0, q, qd, hint);
  EXPECT_DOUBLE_EQ(q[0], 1.0);
  EXPECT_DOUBLE_EQ(q[1], 0.0);
  EXPECT_DOUBLE_EQ(qd[0], 1.0);
  EXPECT_DOUBLE_EQ(qd[1], -1.0);

  // Past the end: clamps to the final point with zero velocity.
  traj.sample(5.0, q, qd, hint);
  EXPECT_DOUBLE_EQ(q[0], 2.0);
  EXPECT_DOUBLE_EQ(qd[0], 0.0);
}

TEST(Trajectory, CubicHermiteSmoothStep)
{
  const auto traj = make_cubic();
  std::vector<double> q(1), qd(1);
  size_t hint = 0;

  // Midpoint of the 0->1 smooth step: q = 0.5, velocity maximal = 1.5.
  traj.sample(0.5, q, qd, hint);
  EXPECT_NEAR(q[0], 0.5, 1e-12);
  EXPECT_NEAR(qd[0], 1.5, 1e-12);

  // Quarter point of 3s^2 - 2s^3.
  traj.sample(0.25, q, qd, hint);
  EXPECT_NEAR(q[0], 3 * 0.0625 - 2 * 0.015625, 1e-12);

  // Velocity approaches zero at both ends.
  traj.sample(0.999, q, qd, hint);
  EXPECT_NEAR(qd[0], 0.0, 1e-2);
}

TEST(Trajectory, QuinticRampIsRestToRest)
{
  const std::vector<double> start = {-0.8, 0.4};
  const std::vector<double> target = {-1.1, -0.2};
  std::vector<double> q(2), qd(2);

  sample_quintic_ramp(start, target, 0.0, 3.0, q, qd);
  EXPECT_EQ(q, start);
  EXPECT_DOUBLE_EQ(qd[0], 0.0);
  EXPECT_DOUBLE_EQ(qd[1], 0.0);

  sample_quintic_ramp(start, target, 1.5, 3.0, q, qd);
  EXPECT_NEAR(q[0], -0.95, 1e-12);
  EXPECT_NEAR(q[1], 0.1, 1e-12);
  EXPECT_NEAR(qd[0], -0.1875, 1e-12);
  EXPECT_NEAR(qd[1], -0.375, 1e-12);

  sample_quintic_ramp(start, target, 3.0, 3.0, q, qd);
  EXPECT_EQ(q, target);
  EXPECT_DOUBLE_EQ(qd[0], 0.0);
  EXPECT_DOUBLE_EQ(qd[1], 0.0);
}

TEST(Trajectory, QuinticRampHasZeroEndpointAcceleration)
{
  const std::vector<double> start = {0.0};
  const std::vector<double> target = {1.0};
  std::vector<double> q(1), qd(1);
  constexpr double duration = 2.0;
  constexpr double epsilon = 1e-6;

  sample_quintic_ramp(start, target, epsilon, duration, q, qd);
  EXPECT_NEAR(qd[0] / epsilon, 0.0, 1e-4);

  sample_quintic_ramp(start, target, duration - epsilon, duration, q, qd);
  EXPECT_NEAR(-qd[0] / epsilon, 0.0, 1e-4);
}

TEST(Trajectory, QuinticSegmentMatchesArbitraryBoundaryConditions)
{
  const std::vector<double> q0 = {0.2};
  const std::vector<double> v0 = {0.3};
  const std::vector<double> a0 = {-0.4};
  const std::vector<double> q1 = {1.1};
  const std::vector<double> v1 = {-0.2};
  const std::vector<double> a1 = {0.5};
  std::vector<double> q(1), qd(1), qdd(1);

  sample_quintic_segment(q0, v0, a0, q1, v1, a1, 0.0, 2.0, q, qd, qdd);
  EXPECT_NEAR(q[0], q0[0], 1e-12);
  EXPECT_NEAR(qd[0], v0[0], 1e-12);
  EXPECT_NEAR(qdd[0], a0[0], 1e-12);

  sample_quintic_segment(q0, v0, a0, q1, v1, a1, 2.0, 2.0, q, qd, qdd);
  EXPECT_NEAR(q[0], q1[0], 1e-12);
  EXPECT_NEAR(qd[0], v1[0], 1e-12);
  EXPECT_NEAR(qdd[0], a1[0], 1e-12);
}

TEST(Trajectory, QuinticTrajectoryDoesNotStopAtIntermediateWaypoint)
{
  const auto traj = make_quintic();
  std::vector<double> q(1), qd(1), qdd(1);
  size_t hint = 0;

  traj.sample(1.0, q, qd, hint, &qdd);
  EXPECT_NEAR(q[0], 1.0, 1e-12);
  EXPECT_NEAR(qd[0], 0.4, 1e-12);
  EXPECT_NEAR(qdd[0], -0.2, 1e-12);
}

TEST(Trajectory, QuinticAccelerationIsContinuousAcrossWaypoint)
{
  const auto traj = make_quintic();
  std::vector<double> q(1), qd(1), qdd(1);
  size_t hint = 0;
  constexpr double epsilon = 1e-7;

  traj.sample(1.0 - epsilon, q, qd, hint, &qdd);
  const double acceleration_before = qdd[0];
  const double velocity_before = qd[0];
  traj.sample(1.0 + epsilon, q, qd, hint, &qdd);
  const double acceleration_after = qdd[0];
  const double velocity_after = qd[0];

  EXPECT_NEAR(acceleration_before, -0.2, 1e-4);
  EXPECT_NEAR(acceleration_after, -0.2, 1e-4);
  EXPECT_NEAR(velocity_before, velocity_after, 1e-5);
  EXPECT_NEAR(acceleration_before, acceleration_after, 1e-4);
}

TEST(Trajectory, HintAllowsBackwardSeek)
{
  std::vector<TrajectoryPoint> points(4);
  for (int i = 0; i < 4; ++i) {
    points[i].time_from_start = i;
    points[i].positions = {static_cast<double>(i)};
  }
  const Trajectory traj(std::move(points), 1);
  std::vector<double> q(1), qd(1);
  size_t hint = 0;

  traj.sample(2.5, q, qd, hint);
  EXPECT_NEAR(q[0], 2.5, 1e-12);
  EXPECT_EQ(hint, 2u);
  // Re-sample earlier with a stale hint.
  traj.sample(0.5, q, qd, hint);
  EXPECT_NEAR(q[0], 0.5, 1e-12);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
