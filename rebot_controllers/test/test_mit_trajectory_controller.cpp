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

#include "rebot_controllers/mit_trajectory_controller.hpp"

namespace
{

class TestableMitTrajectoryController
  : public rebot_controllers::MitTrajectoryController
{
public:
  using MitTrajectoryController::select_trajectory_start_reference;
};

}  // namespace

TEST(MitTrajectoryController, StartsFromHoldCommandWhenHolding)
{
  const std::vector<double> hold_command = {-0.8, 0.4};
  const std::vector<double> last_trajectory_command = {-0.75, 0.35};

  const auto & selected =
    TestableMitTrajectoryController::select_trajectory_start_reference(
    true, hold_command, last_trajectory_command);

  EXPECT_EQ(&selected, &hold_command);
}

TEST(MitTrajectoryController, StartsFromCurrentCommandWhenPreempting)
{
  const std::vector<double> hold_command = {-0.8, 0.4};
  const std::vector<double> last_trajectory_command = {-0.75, 0.35};

  const auto & selected =
    TestableMitTrajectoryController::select_trajectory_start_reference(
    false, hold_command, last_trajectory_command);

  EXPECT_EQ(&selected, &last_trajectory_command);
}
