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

#include "costmap.hpp"

#include <nav2_map_server/map_io.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace autoware::map_loader
{
namespace
{
using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

OccupancyGrid load_grid_map(const std::string & path)
{
  try {
    const auto parameters = nav2_map_server::loadMapYaml(path);
    if (
      !std::isfinite(parameters.resolution) || parameters.resolution <= 0.0 ||
      parameters.resolution > std::numeric_limits<float>::max()) {
      throw std::invalid_argument("resolution must be finite, positive and fit in a float32");
    }
    if (!std::all_of(parameters.origin.begin(), parameters.origin.end(), [](double coordinate) {
          return std::isfinite(coordinate);
        })) {
      throw std::invalid_argument("origin must contain finite x, y and yaw values");
    }
    if (
      parameters.mode != nav2_map_server::MapMode::Raw &&
      !(0.0 <= parameters.free_thresh && parameters.free_thresh < parameters.occupied_thresh &&
        parameters.occupied_thresh <= 1.0)) {
      throw std::invalid_argument("expected 0 <= free_thresh < occupied_thresh <= 1");
    }

    OccupancyGrid grid;
    nav2_map_server::loadMapFromFile(parameters, grid);
    return grid;
  } catch (const std::exception & error) {
    throw std::runtime_error("Failed to load grid map '" + path + "': " + error.what());
  }
}
}  // namespace

class GridMapLoaderNode : public rclcpp::Node
{
public:
  explicit GridMapLoaderNode(const rclcpp::NodeOptions & options) : Node("grid_map_loader", options)
  {
    rcl_interfaces::msg::ParameterDescriptor startup_parameter;
    startup_parameter.read_only = true;
    const auto path = declare_parameter<std::string>("grid_map_path", "", startup_parameter);
    const auto frame = declare_parameter<std::string>("frame_id", "map", startup_parameter);
    const auto threshold =
      declare_parameter<std::int64_t>("obstacle_threshold", 65, startup_parameter);
    const auto radius = declare_parameter<double>("inflation_radius", 0.6, startup_parameter);
    if (path.empty() || frame.empty()) {
      throw std::invalid_argument("grid_map_path and frame_id must both be nonempty");
    }

    auto grid = load_grid_map(path);
    OccupancyGrid costmap;
    costmap.data = make_costmap_data(
      grid.data, grid.info.width, grid.info.height, grid.info.resolution, threshold, radius);
    grid.header.frame_id = frame;
    grid.header.stamp = now();
    grid.info.map_load_time = grid.header.stamp;
    costmap.header = grid.header;
    costmap.info = grid.info;

    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    rclcpp::PublisherOptions publisher_options;
    // Humble delivers transient-local history through DDS, including in a composed node.
    publisher_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    grid_pub_ = create_publisher<OccupancyGrid>("output/global_grid_map", qos, publisher_options);
    costmap_pub_ = create_publisher<OccupancyGrid>("output/global_costmap", qos, publisher_options);
    grid_pub_->publish(grid);
    costmap_pub_->publish(costmap);
    RCLCPP_INFO(
      get_logger(), "Loaded '%s' (%u x %u, %.3f m/cell) and published %s and %s", path.c_str(),
      grid.info.width, grid.info.height, grid.info.resolution, grid_pub_->get_topic_name(),
      costmap_pub_->get_topic_name());
  }

private:
  rclcpp::Publisher<OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr costmap_pub_;
};
}  // namespace autoware::map_loader

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::map_loader::GridMapLoaderNode)
