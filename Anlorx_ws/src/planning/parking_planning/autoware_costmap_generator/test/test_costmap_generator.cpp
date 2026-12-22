// Copyright 2024 TIER IV, Inc.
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

#include "autoware/costmap_generator/costmap_generator.hpp"
#include "autoware/costmap_generator/utils/perception_grid.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using autoware::costmap_generator::CostmapGenerator;
using autoware_internal_planning_msgs::msg::Scenario;

class TestCostmapGenerator : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    set_up_node();
    setup_lanelet_map();
  }

  void set_up_node()
  {
    auto node_options = rclcpp::NodeOptions{};
    const auto costmap_generator_dir =
      ament_index_cpp::get_package_share_directory("autoware_costmap_generator");
    node_options.arguments(
      {"--ros-args", "--params-file",
       costmap_generator_dir + "/config/costmap_generator.param.yaml"});
    costmap_generator_ = std::make_shared<CostmapGenerator>(node_options);
  }

  void setup_lanelet_map()
  {
    const auto lanelet2_path = autoware::test_utils::get_absolute_path_to_lanelet_map(
      "autoware_test_utils", "overlap_map.osm");
    const auto map_bin_msg = autoware::test_utils::make_map_bin_msg(lanelet2_path, 5.0);
    lanelet_map_ = autoware::experimental::lanelet2_utils::remove_const(
      autoware::experimental::lanelet2_utils::from_autoware_map_msgs(map_bin_msg));
  }

  [[nodiscard]] double get_grid_length_x() { return costmap_generator_->costmap_.getLength()[0]; }

  [[nodiscard]] double get_grid_length_y() { return costmap_generator_->costmap_.getLength()[1]; }

  [[nodiscard]] double get_grid_resolution()
  {
    return costmap_generator_->costmap_.getResolution();
  }

  [[nodiscard]] std::vector<std::string> get_grid_layers()
  {
    return costmap_generator_->costmap_.getLayers();
  }

  size_t test_load_road_areas()
  {
    std::vector<geometry_msgs::msg::Polygon> road_areas;
    costmap_generator_->loadRoadAreasFromLaneletMap(lanelet_map_, road_areas);
    return road_areas.size();
  }

  size_t test_load_parking_areas()
  {
    std::vector<geometry_msgs::msg::Polygon> parking_areas;
    costmap_generator_->loadParkingAreasFromLaneletMap(lanelet_map_, parking_areas);
    return parking_areas.size();
  }

  bool test_is_active_by_pos(
    const bool is_within_parking_lot = true, const bool no_lanelet_map = false)
  {
    costmap_generator_->lanelet_map_.reset();
    if (no_lanelet_map) {
      return costmap_generator_->isActive();
    }

    costmap_generator_->lanelet_map_ = lanelet_map_;
    costmap_generator_->param_->activate_by_scenario = false;

    geometry_msgs::msg::PoseStamped::SharedPtr p(new geometry_msgs::msg::PoseStamped());
    p->pose.position.x = 3697.07;
    p->pose.position.y = 73735.49;
    if (!is_within_parking_lot) {
      p->pose.position.x += 10.0;
    }

    costmap_generator_->current_pose_ = p;
    return costmap_generator_->isActive();
  }

  bool test_is_active_by_scenario(
    const bool is_parking_scenario = true, const bool no_lanelet_map = false)
  {
    costmap_generator_->lanelet_map_.reset();
    if (no_lanelet_map) {
      return costmap_generator_->isActive();
    }

    costmap_generator_->lanelet_map_ = lanelet_map_;
    costmap_generator_->param_->activate_by_scenario = true;

    Scenario scenario;
    scenario.current_scenario = is_parking_scenario ? Scenario::PARKING : Scenario::LANEDRIVING;
    if (is_parking_scenario) {
      scenario.activating_scenarios.push_back(Scenario::PARKING);
    }

    costmap_generator_->scenario_ = std::make_shared<Scenario>(scenario);
    return costmap_generator_->isActive();
  }

  void set_continuous_mode() { costmap_generator_->param_->continuous_update = true; }

  void check_input_freshness()
  {
    auto & node = *costmap_generator_;
    set_continuous_mode();
    const rclcpp::Time stamp(10, 0, RCL_ROS_TIME);
    node.param_->input_timeout_sec = 0.5;
    std_msgs::msg::Header header;
    header.frame_id = "map";
    EXPECT_FALSE(node.isFresh(header, stamp));
    header.stamp = stamp;
    EXPECT_TRUE(node.isFresh(header, stamp));
    EXPECT_FALSE(node.isFresh(header, rclcpp::Time(11, 0, RCL_ROS_TIME)));
    EXPECT_FALSE(node.isFresh(header, rclcpp::Time(9, 0, RCL_ROS_TIME)));
    header.frame_id.clear();
    EXPECT_FALSE(node.isFresh(header, stamp));
    EXPECT_FALSE(node.updateDynamicLayers(0.0, stamp));  // No inputs and fallback off.
  }

  void check_grid_delivery()
  {
    using namespace std::chrono_literals;
    using Grid = nav_msgs::msg::OccupancyGrid;
    const std::string ns = "/planning/scenario_planning/parking";
    const std::string topic = ns + "/costmap_generator/occupancy_grid";
    const auto share = ament_index_cpp::get_package_share_directory("autoware_costmap_generator");
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file", share + "/config/costmap_generator.param.yaml",
       "-r", "__ns:=" + ns, "-r", "~/output/occupancy_grid:=" + topic,
       "-r", "~/input/perception_grid:=/perception/occupancy_grid_map/map"});
    options.append_parameter_override("continuous_update", true);
    options.append_parameter_override("use_perception_grid_fallback", true);
    costmap_generator_ = std::make_shared<CostmapGenerator>(options);
    auto & node = *costmap_generator_;
    node.lanelet_map_ = lanelet_map_;
    node.loadRoadAreasFromLaneletMap(lanelet_map_, node.primitives_polygons_);
    auto peer = std::make_shared<rclcpp::Node>("test_local_costmap_subscriber");
    auto input = peer->create_publisher<Grid>(
      "/perception/occupancy_grid_map/map", rclcpp::QoS(1).reliable());
    Grid::ConstSharedPtr received;
    auto sub = peer->create_subscription<Grid>(
      topic, rclcpp::QoS(1).reliable(), [&received](Grid::ConstSharedPtr msg) { received = msg; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(costmap_generator_);
    executor.add_node(peer);
    Grid grid;
    grid.header.frame_id = "map";
    grid.info.resolution = 0.5F;
    grid.info.width = grid.info.height = 300;
    grid.info.origin.position.x = grid.info.origin.position.y = -75.0;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(300 * 300, 1);
    grid.data[150 * 300 + 150] = 99;
    geometry_msgs::msg::TransformStamped pose;
    pose.header.frame_id = "map";
    pose.child_frame_id = "base_link";
    pose.transform.rotation.w = 1.0;
    auto spin = [&](bool feed) {
      pose.header.stamp = node.now();
      node.tf_buffer_.setTransform(pose, "test");
      if (feed) {
        grid.header.stamp = pose.header.stamp;
        input->publish(grid);
      }
      executor.spin_some();
      std::this_thread::sleep_for(10ms);
    };
    const auto deadline = std::chrono::steady_clock::now() + 6s;
    while (!received && std::chrono::steady_clock::now() < deadline) spin(true);
    ASSERT_TRUE(received);
    EXPECT_EQ(received->header.frame_id, "map");
    ASSERT_EQ(received->data.size(), 233U * 233U);
    EXPECT_EQ(received->data[116 * 233 + 116], 100);
    EXPECT_EQ(sub->get_publisher_count(), 1U);
    EXPECT_GT(node.grid_fallback_count_, 0U);
    for (int i = 0; i < 80; ++i) spin(false);
    received.reset();
    for (int i = 0; i < 30; ++i) spin(false);
    EXPECT_FALSE(received);
    for (int i = 0; i < 50 && !received; ++i) spin(true);
    EXPECT_TRUE(received);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
    costmap_generator_ = nullptr;
    lanelet_map_ = nullptr;
  }

  std::shared_ptr<CostmapGenerator> costmap_generator_;
  lanelet::LaneletMapPtr lanelet_map_;
};

TEST_F(TestCostmapGenerator, testInitializeGridmap)
{
  const double grid_resolution = get_grid_resolution();
  const double grid_length_x = get_grid_length_x();
  const double grid_length_y = get_grid_length_y();
  EXPECT_FLOAT_EQ(grid_resolution, 0.3);
  EXPECT_TRUE(70.0 - grid_length_x < grid_resolution);
  EXPECT_TRUE(70.0 - grid_length_y < grid_resolution);

  const auto grid_layers = get_grid_layers();

  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "points") != grid_layers.end());
  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "objects") != grid_layers.end());
  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "primitives") != grid_layers.end());
  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "combined") != grid_layers.end());
}

TEST_F(TestCostmapGenerator, testLoadAreasFromLaneletMap)
{
  EXPECT_EQ(test_load_road_areas(), 12ul);
  EXPECT_EQ(test_load_parking_areas(), 10ul);
}

TEST_F(TestCostmapGenerator, testIsActive)
{
  EXPECT_TRUE(test_is_active_by_pos());
  EXPECT_FALSE(test_is_active_by_pos(false));
  EXPECT_FALSE(test_is_active_by_pos(true, true));

  EXPECT_TRUE(test_is_active_by_scenario());
  EXPECT_FALSE(test_is_active_by_scenario(false));
  EXPECT_FALSE(test_is_active_by_scenario(true, true));
}

TEST_F(TestCostmapGenerator, continuousModePreservesMapRequirement)
{
  set_continuous_mode();
  EXPECT_FALSE(test_is_active_by_pos(false, true));
  EXPECT_TRUE(test_is_active_by_pos(false));
  EXPECT_TRUE(test_is_active_by_scenario(false));
}

TEST_F(TestCostmapGenerator, continuousModeRequiresFreshInputs)
{
  check_input_freshness();
}

TEST_F(TestCostmapGenerator, publishesAtParkingTopicAndStopsOnStaleGrid)
{
  check_grid_delivery();
}

TEST(PerceptionGrid, respectsOrientationOverlapUnknownAndCoverage)
{
  using autoware::costmap_generator::PerceptionGridView;
  std::vector<std::int8_t> cells{1, 99, -1, 1, 1, 50};
  const PerceptionGridView grid{3, 2, 1.0, -1.5, -1.0, cells};
  grid_map::Matrix layer(3, 2);
  ASSERT_TRUE(grid.project(layer, 0, 0, 1.0, 0, 1));
  EXPECT_FLOAT_EQ(layer(0, 0), 1.0F);  // Upper right: unknown (50).
  EXPECT_FLOAT_EQ(layer(1, 0), 0.0F);
  EXPECT_FLOAT_EQ(layer(1, 1), 1.0F);  // Lower middle: obstacle (99).
  EXPECT_FLOAT_EQ(layer(2, 1), 0.0F);
  EXPECT_FLOAT_EQ(layer(0, 1), 1.0F);  // Lower right: unknown (-1).
  EXPECT_FALSE(grid.project(layer, 0.1, 0, 1.0, 0, 1));
  grid_map::Matrix small(1, 1);
  ASSERT_TRUE(grid.project(small, -0.6, -0.5, 0.3, 0, 1));
  EXPECT_FLOAT_EQ(small(0, 0), 1.0F);  // Center free, edge overlaps obstacle.
  cells.pop_back();
  EXPECT_FALSE(grid.valid());
}
