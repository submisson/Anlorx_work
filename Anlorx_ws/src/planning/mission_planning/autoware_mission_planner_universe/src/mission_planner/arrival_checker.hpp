// Copyright 2022 TIER IV, Inc.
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

#ifndef MISSION_PLANNER__ARRIVAL_CHECKER_HPP_
#define MISSION_PLANNER__ARRIVAL_CHECKER_HPP_

#include <autoware/motion_utils/vehicle/vehicle_state_checker.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_planning_msgs/msg/pose_with_uuid_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <optional>

namespace autoware::mission_planner_universe
{

class ArrivalChecker
{
public:
  using PoseWithUuidStamped = autoware_planning_msgs::msg::PoseWithUuidStamped;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  explicit ArrivalChecker(rclcpp::Node * node);
  void set_goal();
  void interrupt();
  void set_goal(
    const PoseWithUuidStamped & goal, double radius = 0.0, double yaw_tolerance = 0.0);
  bool is_arrived(
    const PoseStamped & pose,
    const geometry_msgs::msg::Twist & twist = geometry_msgs::msg::Twist{});

private:
  double radius_{0.0};
  double yaw_tolerance_{0.0};
  std::optional<rclcpp::Time> stationary_since_;
  std::optional<rclcpp::Time> last_sample_;
  double angle_;
  double duration_;
  double arrival_check_lateral_distance_;
  double arrival_check_longitudinal_undershoot_distance_;
  double arrival_check_longitudinal_overshoot_distance_;
  std::optional<PoseWithUuidStamped> goal_with_uuid_;
  autoware::motion_utils::VehicleStopChecker vehicle_stop_checker_;
};

}  // namespace autoware::mission_planner_universe

#endif  // MISSION_PLANNER__ARRIVAL_CHECKER_HPP_
