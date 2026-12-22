// Copyright 2026 The Autoware Contributors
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

#ifndef GRID_MAP_LOADER__GRID_MAP_LOADER_NODE_HPP_
#define GRID_MAP_LOADER__GRID_MAP_LOADER_NODE_HPP_

#include "lanelet_mask.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <array>
#include <cstdint>
#include <set>
#include <vector>

namespace autoware::map_loader
{
class GridMapLoaderNode : public rclcpp::Node
{
public:
  explicit GridMapLoaderNode(const rclcpp::NodeOptions & options);

private:
  using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
  using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;
  using Readers = std::set<std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>>;

  void on_lanelet_map(LaneletMapBin::ConstSharedPtr msg);
  void publish_costmap(std::vector<std::int8_t> data, bool update_stamp);
  void replay_if_needed(
    const rclcpp::Publisher<OccupancyGrid>::SharedPtr & pub, const OccupancyGrid & map,
    Readers & known);

  OccupancyGrid grid_;
  OccupancyGrid costmap_;
  Readers grid_readers_;
  Readers costmap_readers_;
  rclcpp::TimerBase::SharedPtr replay_timer_;
  std::vector<std::int8_t> base_costmap_;
  GridGeometry geometry_{};
  std::int64_t obstacle_threshold_{};
  double inflation_radius_{};
  bool use_wayarea_{};
  bool use_parkinglot_{};
  bool inflate_lanelet_boundary_{};
  rclcpp::Publisher<OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Subscription<LaneletMapBin>::SharedPtr lanelet_sub_;
};
}  // namespace autoware::map_loader

#endif  // GRID_MAP_LOADER__GRID_MAP_LOADER_NODE_HPP_
