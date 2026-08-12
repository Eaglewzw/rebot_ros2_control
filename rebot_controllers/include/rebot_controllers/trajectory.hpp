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

#ifndef REBOT_CONTROLLERS__TRAJECTORY_HPP_
#define REBOT_CONTROLLERS__TRAJECTORY_HPP_

/// \file trajectory.hpp
/// \brief Preprocessed joint trajectory with realtime-safe sampling.
///
/// Interpolation follows the official joint_trajectory_controller semantics:
/// quintic Hermite when position, velocity and acceleration are given, cubic
/// Hermite when position and velocity are given, and linear otherwise.
/// Preprocessing (joint reordering, validation) happens in the non-realtime
/// action callback; sample() is allocation-free.

#include <algorithm>
#include <vector>

namespace rebot_controllers
{

struct TrajectoryPoint
{
  double time_from_start{0.0};
  std::vector<double> positions;
  std::vector<double> velocities;  ///< empty when not provided
  std::vector<double> accelerations;  ///< empty when not provided
};

inline void sample_quintic_dof(
  double start_position, double start_velocity, double start_acceleration,
  double target_position, double target_velocity, double target_acceleration,
  double s, double duration, double & position, double & velocity, double & acceleration)
{
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double s4 = s3 * s;
  const double s5 = s4 * s;
  const double duration2 = duration * duration;

  // q(s) = c0 + c1*s + ... + c5*s^5. Convert time derivatives to
  // derivatives with respect to normalized segment time s.
  const double c0 = start_position;
  const double c1 = start_velocity * duration;
  const double c2 = 0.5 * start_acceleration * duration2;
  const double position_remainder = target_position - c0 - c1 - c2;
  const double velocity_remainder = target_velocity * duration - c1 - 2.0 * c2;
  const double acceleration_remainder = target_acceleration * duration2 - 2.0 * c2;
  const double c3 =
    10.0 * position_remainder - 4.0 * velocity_remainder + 0.5 * acceleration_remainder;
  const double c4 =
    -15.0 * position_remainder + 7.0 * velocity_remainder - acceleration_remainder;
  const double c5 =
    6.0 * position_remainder - 3.0 * velocity_remainder + 0.5 * acceleration_remainder;

  position = c0 + c1 * s + c2 * s2 + c3 * s3 + c4 * s4 + c5 * s5;
  velocity =
    (c1 + 2.0 * c2 * s + 3.0 * c3 * s2 + 4.0 * c4 * s3 + 5.0 * c5 * s4) /
    duration;
  acceleration =
    (2.0 * c2 + 6.0 * c3 * s + 12.0 * c4 * s2 + 20.0 * c5 * s3) / duration2;
}

/// Sample a quintic Hermite segment with arbitrary position, velocity and
/// acceleration at both endpoints. All vectors must have the same size.
inline void sample_quintic_segment(
  const std::vector<double> & start_position, const std::vector<double> & start_velocity,
  const std::vector<double> & start_acceleration, const std::vector<double> & target_position,
  const std::vector<double> & target_velocity, const std::vector<double> & target_acceleration,
  double elapsed, double duration, std::vector<double> & positions,
  std::vector<double> & velocities, std::vector<double> & accelerations)
{
  const double s = std::clamp(elapsed / duration, 0.0, 1.0);
  for (size_t i = 0; i < start_position.size(); ++i) {
    sample_quintic_dof(
      start_position[i], start_velocity[i], start_acceleration[i],
      target_position[i], target_velocity[i], target_acceleration[i], s, duration,
      positions[i], velocities[i], accelerations[i]);
  }
}

/// Sample a rest-to-rest quintic ramp. The 10s^3-15s^4+6s^5 blend has zero
/// velocity and acceleration at both endpoints.
inline void sample_quintic_ramp(
  const std::vector<double> & start, const std::vector<double> & target,
  double elapsed, double duration, std::vector<double> & positions,
  std::vector<double> & velocities)
{
  if (elapsed <= 0.0) {
    std::copy(start.begin(), start.end(), positions.begin());
    std::fill(velocities.begin(), velocities.end(), 0.0);
    return;
  }
  if (elapsed >= duration) {
    std::copy(target.begin(), target.end(), positions.begin());
    std::fill(velocities.begin(), velocities.end(), 0.0);
    return;
  }

  const double s = std::clamp(elapsed / duration, 0.0, 1.0);
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double blend = s3 * (10.0 + s * (-15.0 + 6.0 * s));
  const double blend_velocity = 30.0 * s2 * (1.0 - s) * (1.0 - s) / duration;

  for (size_t i = 0; i < start.size(); ++i) {
    const double delta = target[i] - start[i];
    positions[i] = start[i] + blend * delta;
    velocities[i] = blend_velocity * delta;
  }
}

class Trajectory
{
public:
  Trajectory() = default;
  Trajectory(std::vector<TrajectoryPoint> points, size_t dof)
  : points_(std::move(points)), dof_(dof) {}

  bool empty() const {return points_.empty();}
  size_t dof() const {return dof_;}
  double duration() const {return points_.empty() ? 0.0 : points_.back().time_from_start;}
  const std::vector<TrajectoryPoint> & points() const {return points_;}

  /// Sample positions/velocities at `t` seconds from start into the given
  /// buffers (size dof). Clamps to the endpoints outside the time range.
  /// `hint` caches the last segment index for O(1) forward playback.
  void sample(
    double t, std::vector<double> & positions, std::vector<double> & velocities,
    size_t & hint, std::vector<double> * accelerations = nullptr) const
  {
    if (points_.empty()) {return;}
    if (t <= points_.front().time_from_start) {
      copy_point(points_.front(), positions, velocities, accelerations, false);
      return;
    }
    if (t >= points_.back().time_from_start) {
      copy_point(points_.back(), positions, velocities, accelerations, true);
      return;
    }
    if (hint >= points_.size() - 1) {hint = 0;}
    while (points_[hint + 1].time_from_start < t) {++hint;}
    while (hint > 0 && points_[hint].time_from_start > t) {--hint;}

    const TrajectoryPoint & p0 = points_[hint];
    const TrajectoryPoint & p1 = points_[hint + 1];
    const double dt = p1.time_from_start - p0.time_from_start;
    const double s = (t - p0.time_from_start) / dt;
    const bool quintic =
      !p0.velocities.empty() && !p1.velocities.empty() &&
      !p0.accelerations.empty() && !p1.accelerations.empty();
    const bool cubic = !p0.velocities.empty() && !p1.velocities.empty();

    if (quintic) {
      if (accelerations) {
        sample_quintic_segment(
          p0.positions, p0.velocities, p0.accelerations,
          p1.positions, p1.velocities, p1.accelerations,
          t - p0.time_from_start, dt, positions, velocities, *accelerations);
      } else {
        // Avoid allocating in the realtime path when acceleration output is
        // not requested; evaluate only position and velocity per joint below.
        sample_quintic_without_acceleration(p0, p1, s, dt, positions, velocities);
      }
      return;
    }

    for (size_t i = 0; i < dof_; ++i) {
      const double q0 = p0.positions[i];
      const double q1 = p1.positions[i];
      if (cubic) {
        // Cubic Hermite basis.
        const double v0 = p0.velocities[i];
        const double v1 = p1.velocities[i];
        const double s2 = s * s;
        const double s3 = s2 * s;
        positions[i] = (2 * s3 - 3 * s2 + 1) * q0 + (s3 - 2 * s2 + s) * dt * v0 +
          (-2 * s3 + 3 * s2) * q1 + (s3 - s2) * dt * v1;
        velocities[i] = ((6 * s2 - 6 * s) * q0 + (3 * s2 - 4 * s + 1) * dt * v0 +
          (-6 * s2 + 6 * s) * q1 + (3 * s2 - 2 * s) * dt * v1) / dt;
        if (accelerations) {
          (*accelerations)[i] =
            ((12.0 * s - 6.0) * q0 + (6.0 * s - 4.0) * dt * v0 +
            (-12.0 * s + 6.0) * q1 + (6.0 * s - 2.0) * dt * v1) / (dt * dt);
        }
      } else {
        positions[i] = q0 + s * (q1 - q0);
        velocities[i] = (q1 - q0) / dt;
        if (accelerations) {(*accelerations)[i] = 0.0;}
      }
    }
  }

private:
  static void copy_point(
    const TrajectoryPoint & p, std::vector<double> & positions, std::vector<double> & velocities,
    std::vector<double> * accelerations, bool zero_derivatives)
  {
    for (size_t i = 0; i < p.positions.size(); ++i) {
      positions[i] = p.positions[i];
      velocities[i] = (!zero_derivatives && !p.velocities.empty()) ? p.velocities[i] : 0.0;
      if (accelerations) {
        (*accelerations)[i] =
          (!zero_derivatives && !p.accelerations.empty()) ? p.accelerations[i] : 0.0;
      }
    }
  }

  static void sample_quintic_without_acceleration(
    const TrajectoryPoint & p0, const TrajectoryPoint & p1, double s, double duration,
    std::vector<double> & positions, std::vector<double> & velocities)
  {
    for (size_t i = 0; i < p0.positions.size(); ++i) {
      double acceleration = 0.0;
      sample_quintic_dof(
        p0.positions[i], p0.velocities[i], p0.accelerations[i],
        p1.positions[i], p1.velocities[i], p1.accelerations[i], s, duration,
        positions[i], velocities[i], acceleration);
    }
  }

  std::vector<TrajectoryPoint> points_;
  size_t dof_{0};
};

}  // namespace rebot_controllers

#endif  // REBOT_CONTROLLERS__TRAJECTORY_HPP_
