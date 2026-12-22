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

#include "costmap.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>

#include <nav2_map_server/map_io.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <lanelet2_core/LaneletMap.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::map_loader
{
namespace
{
using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

OccupancyGrid load_grid_map(const std::string & path, double & origin_yaw)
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
    origin_yaw = parameters.origin[2];
    return grid;
  } catch (const std::exception & error) {
    throw std::runtime_error("Failed to load grid map '" + path + "': " + error.what());
  }
}
// Use the same road/parking queries as autoware_costmap_generator. Keep double
// precision and avoid Point32 truncation in large projected map coordinates.
std::vector<Polygon2d> extract_drivable_polygons(
  const autoware_map_msgs::msg::LaneletMapBin & msg, const bool use_wayarea,
  const bool use_parkinglot)
{
  const auto map = autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(msg));
  if (!map) {
    throw std::runtime_error("LaneletMapBin conversion returned a null map");
  }
  std::vector<Polygon2d> polygons;
  if (use_wayarea) {
    const auto roads = lanelet::utils::query::roadLanelets(lanelet::utils::query::laneletLayer(map));
    for (const auto & road : roads) {
      Polygon2d polygon;
      for (const auto & point : road.polygon3d().basicPolygon()) {
        polygon.push_back({point.x(), point.y()});
      }
      polygons.push_back(std::move(polygon));
    }
  }
  if (use_parkinglot) {
    const auto append = [&polygons](const lanelet::ConstPolygon3d & parking_polygon) {
      Polygon2d polygon;
      polygon.reserve(parking_polygon.size());
      for (const auto & point : parking_polygon) {
        polygon.push_back({point.x(), point.y()});
      }
      polygons.push_back(std::move(polygon));
    };
    for (const auto & lot : lanelet::utils::query::getAllParkingLots(map)) {
      append(lot);
    }
    for (const auto & space : lanelet::utils::query::getAllParkingSpaces(map)) {
      lanelet::ConstPolygon3d polygon;
      lanelet::utils::lineStringWithWidthToPolygon(space, &polygon);
      append(polygon);
    }
  }
  return polygons;
}
}  // namespace

GridMapLoaderNode::GridMapLoaderNode(const rclcpp::NodeOptions & options)
: Node("grid_map_loader", options)
{
  rcl_interfaces::msg::ParameterDescriptor startup_parameter;
  startup_parameter.read_only = true;
  const auto path = declare_parameter<std::string>("grid_map_path", "", startup_parameter);
  const auto frame = declare_parameter<std::string>("frame_id", "map", startup_parameter);
  obstacle_threshold_ = declare_parameter<std::int64_t>("obstacle_threshold", 65, startup_parameter);
  inflation_radius_ = declare_parameter<double>("inflation_radius", 0.6, startup_parameter);
  use_wayarea_ = declare_parameter<bool>("use_wayarea", false, startup_parameter);
  use_parkinglot_ = declare_parameter<bool>("use_parkinglot", false, startup_parameter);
  inflate_lanelet_boundary_ =
    declare_parameter<bool>("inflate_lanelet_boundary", false, startup_parameter);
  const bool replay =
    declare_parameter<bool>("replay_for_volatile_subscribers", false, startup_parameter);
  if (path.empty() || frame.empty()) {
    throw std::invalid_argument("grid_map_path and frame_id must both be nonempty");
  }

  double origin_yaw = 0.0;
  grid_ = load_grid_map(path, origin_yaw);
  base_costmap_ = make_costmap_data(
    grid_.data, grid_.info.width, grid_.info.height, grid_.info.resolution, obstacle_threshold_,
    inflation_radius_);
  geometry_ = {
    grid_.info.width, grid_.info.height, grid_.info.resolution, grid_.info.origin.position.x,
    grid_.info.origin.position.y, origin_yaw};
  grid_.header.frame_id = frame;
  grid_.header.stamp = now();
  grid_.info.map_load_time = grid_.header.stamp;

  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  rclcpp::PublisherOptions publisher_options;
  // Humble delivers transient-local history through DDS, including in a composed node.
  publisher_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  grid_pub_ = create_publisher<OccupancyGrid>("output/global_grid_map", qos, publisher_options);
  costmap_pub_ = create_publisher<OccupancyGrid>("output/global_costmap", qos, publisher_options);
  grid_pub_->publish(grid_);
  RCLCPP_INFO(
    get_logger(), "Loaded '%s' (%u x %u, %.3f m/cell) and published %s", path.c_str(),
    grid_.info.width, grid_.info.height, grid_.info.resolution, grid_pub_->get_topic_name());

  if (replay) {
    // Graph polling is cheap compared with continuously sending two multi-MB grids.
    // The timer and Lanelet callbacks share the default mutually exclusive group.
    replay_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
      replay_if_needed(grid_pub_, grid_, grid_readers_);
      replay_if_needed(costmap_pub_, costmap_, costmap_readers_);
    });
  }

  if (!use_wayarea_ && !use_parkinglot_) {
    publish_costmap(std::move(base_costmap_), false);
    return;
  }

  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  lanelet_sub_ = create_subscription<LaneletMapBin>(
    "input/vector_map", qos,
    [this](LaneletMapBin::ConstSharedPtr msg) { on_lanelet_map(msg); }, subscription_options);
  // Do not publish an unconstrained costmap while waiting for the vector map.
  RCLCPP_INFO(
    get_logger(), "Waiting for %s before publishing the Lanelet-constrained costmap",
    lanelet_sub_->get_topic_name());
}

void GridMapLoaderNode::on_lanelet_map(LaneletMapBin::ConstSharedPtr msg)
{
  try {
    // A global map is static. A mismatched frame must not silently rasterize in the wrong place.
    if (msg->header.frame_id != grid_.header.frame_id) {
      throw std::invalid_argument(
        "Lanelet frame '" + msg->header.frame_id + "' differs from grid frame '" +
        grid_.header.frame_id + "'");
    }
    const auto polygons = extract_drivable_polygons(*msg, use_wayarea_, use_parkinglot_);
    const auto mask = rasterize_drivable_area(geometry_, polygons);
    const auto drivable_count = std::count(mask.begin(), mask.end(), std::uint8_t{1});
    if (drivable_count == 0) {
      RCLCPP_WARN(
        get_logger(), "No selected Lanelet area overlaps grid cell centers; publishing all 100");
    }

    // Rebuild from the original occupancy/base costmap on every message; never accumulate masks.
    auto costs = inflate_lanelet_boundary_
                   ? make_costmap_data(
                       apply_drivable_mask(grid_.data, mask), geometry_.width, geometry_.height,
                       grid_.info.resolution, obstacle_threshold_, inflation_radius_)
                   : apply_drivable_mask(base_costmap_, mask);
    publish_costmap(std::move(costs), true);
    RCLCPP_INFO(
      get_logger(), "Lanelet costmap updated: %zu polygons, %zu/%zu cells inside selected areas",
      polygons.size(), static_cast<std::size_t>(drivable_count), mask.size());
  } catch (const std::exception & error) {
    // Fail closed rather than retaining a potentially stale, less restrictive costmap.
    RCLCPP_ERROR(get_logger(), "Lanelet costmap update failed: %s; publishing all 100", error.what());
    publish_costmap(std::vector<std::int8_t>(grid_.data.size(), 100), true);
  }
}

void GridMapLoaderNode::publish_costmap(std::vector<std::int8_t> data, const bool update_stamp)
{
  costmap_.header = grid_.header;
  costmap_.info = grid_.info;
  if (update_stamp) {
    costmap_.header.stamp = now();
  }
  costmap_.data = std::move(data);
  costmap_pub_->publish(costmap_);
  RCLCPP_INFO(
    get_logger(), "Published %s (%u x %u, frame=%s, wayarea=%d, parkinglot=%d)",
    costmap_pub_->get_topic_name(), costmap_.info.width, costmap_.info.height,
    costmap_.header.frame_id.c_str(), use_wayarea_, use_parkinglot_);
}

void GridMapLoaderNode::replay_if_needed(
  const rclcpp::Publisher<OccupancyGrid>::SharedPtr & pub, const OccupancyGrid & map,
  Readers & known)
{
  // An empty costmap means we are still waiting for the requested Lanelet mask.
  if (map.data.empty()) return;
  if (pub->get_subscription_count() == 0) {
    known.clear();
    return;
  }

  Readers current;
  bool replay = false;
  for (const auto & reader : get_subscriptions_info_by_topic(pub->get_topic_name())) {
    if (
      reader.topic_type() == "nav_msgs/msg/OccupancyGrid" &&
      reader.qos_profile().get_rmw_qos_profile().durability == RMW_QOS_POLICY_DURABILITY_VOLATILE) {
      current.insert(reader.endpoint_gid());
      replay = replay || known.count(reader.endpoint_gid()) == 0;
    }
  }
  if (replay) {
    // Keep the original stamp. DDS sends this sample to all matched readers on this topic.
    pub->publish(map);
    RCLCPP_INFO(get_logger(), "Replayed %s for new volatile subscriber(s)", pub->get_topic_name());
  }
  known.swap(current);
}
}  // namespace autoware::map_loader

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::map_loader::GridMapLoaderNode)
