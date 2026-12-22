// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__FREESPACE_PLANNER__COSTMAP_FUSION_HPP_
#define AUTOWARE__FREESPACE_PLANNER__COSTMAP_FUSION_HPP_

#include <geometry_msgs/msg/transform.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace autoware::freespace_planner
{
// Validate dimensions and planar grid geometry. Throws std::invalid_argument on failure.
void validateCostmap(const nav_msgs::msg::OccupancyGrid & grid);

// Output retains local grid metadata and every local obstacle/unknown cell.
// global_from_local transforms the local header frame to the global header frame.
nav_msgs::msg::OccupancyGrid fuseCostmaps(
  const nav_msgs::msg::OccupancyGrid & local, const nav_msgs::msg::OccupancyGrid & global,
  const geometry_msgs::msg::Transform & global_from_local, int global_obstacle_threshold,
  bool outside_global_costmap_is_obstacle);
}  // namespace autoware::freespace_planner
#endif  // AUTOWARE__FREESPACE_PLANNER__COSTMAP_FUSION_HPP_
