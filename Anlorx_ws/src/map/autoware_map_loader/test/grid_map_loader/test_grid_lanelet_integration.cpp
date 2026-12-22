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

#include "grid_map_loader_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/lanelet2_utils/conversion.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

namespace
{
using autoware::map_loader::GridMapLoaderNode;
using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;
using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using namespace std::chrono_literals;

// Make a road covering [left, right) grid columns in the rotated example map.
LaneletMapBin road_map(double left, double right)
{
  const auto point = [](double x, double y) {
    return lanelet::Point3d(
      lanelet::utils::getId(), -2.0 + 0.25 * (std::cos(0.35) * x - std::sin(0.35) * y),
      3.0 + 0.25 * (std::sin(0.35) * x + std::cos(0.35) * y), 0.0);
  };
  lanelet::LineString3d left_bound(lanelet::utils::getId(), {point(left, 0), point(left, 6)});
  lanelet::LineString3d right_bound(lanelet::utils::getId(), {point(right, 0), point(right, 6)});
  lanelet::Lanelet road(lanelet::utils::getId(), left_bound, right_bound);
  road.setAttribute("subtype", "road");
  auto map = std::make_shared<lanelet::LaneletMap>();
  map->add(road);
  auto msg = autoware::experimental::lanelet2_utils::to_autoware_map_msgs(map);
  msg.header.frame_id = "map";
  return msg;
}

class GridLaneletIntegration : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(GridLaneletIntegration, LatchedInputUpdatesAndFailClosed)
{
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  auto client = std::make_shared<rclcpp::Node>("grid_lanelet_client", "/grid_lanelet_test");
  auto pub = client->create_publisher<LaneletMapBin>("input/vector_map", qos);
  // The initial vector map is published before the loader subscribes.
  pub->publish(road_map(0, 4));

  auto options = rclcpp::NodeOptions();
  options.arguments({"--ros-args", "-r", "__ns:=/grid_lanelet_test"});
  options.append_parameter_override(
    "grid_map_path", ament_index_cpp::get_package_share_directory("autoware_map_loader") +
                       "/examples/grid_map.yaml");
  options.append_parameter_override("use_wayarea", true);
  options.append_parameter_override("inflation_radius", 0.0);
  auto loader = std::make_shared<GridMapLoaderNode>(options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(client);
  executor.add_node(loader);
  OccupancyGrid::ConstSharedPtr grid;
  OccupancyGrid::ConstSharedPtr cost;
  auto grid_sub = client->create_subscription<OccupancyGrid>(
    "output/global_grid_map", qos, [&grid](OccupancyGrid::ConstSharedPtr msg) { grid = msg; });
  auto cost_sub = client->create_subscription<OccupancyGrid>(
    "output/global_costmap", qos, [&cost](OccupancyGrid::ConstSharedPtr msg) { cost = msg; });
  const auto wait_for = [&](const auto & condition) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!condition() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(10ms);
    }
    return condition();
  };
  ASSERT_TRUE(wait_for([&]() { return grid && cost; }));
  ASSERT_EQ(cost->data.size(), 54U);
  EXPECT_EQ(cost->info, grid->info);
  EXPECT_EQ(cost->data[0], 0);
  EXPECT_EQ(cost->data[4], 100);
  EXPECT_EQ(cost->data[10], -1);  // Unknown inside.
  EXPECT_EQ(cost->data[11], 100);  // PGM obstacle inside.
  EXPECT_EQ(grid->data[4], 0);  // Raw occupancy is unchanged.

  cost.reset();
  pub->publish(road_map(4, 9));
  ASSERT_TRUE(wait_for([&]() { return static_cast<bool>(cost); }));
  EXPECT_EQ(cost->data[0], 100);
  EXPECT_EQ(cost->data[4], 0);  // New allowed region is restored from original occupancy.
  EXPECT_EQ(cost->data[53], -1);

  cost.reset();
  auto invalid = road_map(0, 9);
  invalid.header.frame_id = "odom";
  pub->publish(invalid);
  ASSERT_TRUE(wait_for([&]() { return static_cast<bool>(cost); }));
  EXPECT_TRUE(std::all_of(cost->data.begin(), cost->data.end(), [](auto v) { return v == 100; }));
}
}  // namespace
