// Copyright 2020-2024 Tier IV, Inc.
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

/*
 *  Copyright (c) 2018, Nagoya University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice, private_node
 *    list of conditions and the following disclaimer.
 *
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    private_node list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 *  * Neither the name of Autoware nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    private_node software without specific prior written permission.
 *
 *  private_node SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 *  SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 *  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF private_node SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ********************/

#include "autoware/costmap_generator/costmap_generator.hpp"

#include "autoware/costmap_generator/utils/object_map_utils.hpp"
#include "autoware/costmap_generator/utils/perception_grid.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_lanelet2_extension/visualization/visualization.hpp>
#include <pcl_ros/transforms.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <tf2/time.hpp>
#include <tf2/utils.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <lanelet2_core/Forward.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{

// Copied from scenario selector
geometry_msgs::msg::PoseStamped::ConstSharedPtr getCurrentPose(
  const tf2_ros::Buffer & tf_buffer, const rclcpp::Logger & logger,
  const rclcpp::Clock::SharedPtr clock)
{
  geometry_msgs::msg::TransformStamped tf_current_pose;

  try {
    tf_current_pose = tf_buffer.lookupTransform("map", "base_link", tf2::TimePointZero);
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR_THROTTLE(logger, *clock, 5000, "%s", ex.what());
    return nullptr;
  }

  geometry_msgs::msg::PoseStamped::SharedPtr p(new geometry_msgs::msg::PoseStamped());
  p->header = tf_current_pose.header;
  p->pose.orientation = tf_current_pose.transform.rotation;
  p->pose.position.x = tf_current_pose.transform.translation.x;
  p->pose.position.y = tf_current_pose.transform.translation.y;
  p->pose.position.z = tf_current_pose.transform.translation.z;

  return geometry_msgs::msg::PoseStamped::ConstSharedPtr(p);
}

// copied from scenario selector
std::shared_ptr<lanelet::ConstPolygon3d> findNearestParkinglot(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const lanelet::BasicPoint2d & current_position)
{
  auto linked_parking_lot = std::make_shared<lanelet::ConstPolygon3d>();
  const auto result = lanelet::utils::query::getLinkedParkingLot(
    current_position, lanelet_map_ptr, linked_parking_lot.get());

  if (result) {
    return linked_parking_lot;
  }
  return {};
}

// copied from scenario selector
bool isInParkingLot(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const geometry_msgs::msg::Pose & current_pose)
{
  const auto & p = current_pose.position;
  const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

  const auto nearest_parking_lot =
    findNearestParkinglot(lanelet_map_ptr, search_point.basicPoint2d());

  if (!nearest_parking_lot) {
    return false;
  }

  return lanelet::geometry::within(search_point, nearest_parking_lot->basicPolygon());
}

pcl::PointCloud<pcl::PointXYZ> getTransformedPointCloud(
  const sensor_msgs::msg::PointCloud2 & pointcloud_msg,
  const geometry_msgs::msg::Transform & transform)
{
  const Eigen::Matrix4f transform_matrix = tf2::transformToEigen(transform).matrix().cast<float>();

  sensor_msgs::msg::PointCloud2 transformed_msg;
  pcl_ros::transformPointCloud(transform_matrix, pointcloud_msg, transformed_msg);

  pcl::PointCloud<pcl::PointXYZ> transformed_pointcloud;
  pcl::fromROSMsg(transformed_msg, transformed_pointcloud);

  return transformed_pointcloud;
}

std::vector<geometry_msgs::msg::Polygon> getTransformedPrimitives(
  const std::vector<geometry_msgs::msg::Polygon> & in_polygons,
  const geometry_msgs::msg::TransformStamped & transform)
{
  std::vector<geometry_msgs::msg::Polygon> out_polygons;
  for (const auto & polygon : in_polygons) {
    geometry_msgs::msg::Polygon transformed_polygon;
    tf2::doTransform(polygon, transformed_polygon, transform);
    out_polygons.emplace_back(transformed_polygon);
  }
  return out_polygons;
}

}  // namespace

namespace autoware::costmap_generator
{
CostmapGenerator::CostmapGenerator(const rclcpp::NodeOptions & node_options)
: Node("costmap_generator", node_options), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{
  param_listener_ = std::make_shared<::costmap_generator_node::ParamListener>(
    this->get_node_parameters_interface());
  param_ = std::make_shared<::costmap_generator_node::Params>(param_listener_->get_params());

  // Lanelet map subscriber
  sub_lanelet_bin_map_ = this->create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS{1}.transient_local(),
    std::bind(&CostmapGenerator::onLaneletMapBin, this, std::placeholders::_1));

  // The timer and all of these callbacks share the mutually exclusive default callback group.
  // Depth one bounds DDS backlog and the timer always sees the newest delivered sample.
  const auto sensor_qos = rclcpp::QoS(1).best_effort();
  if (param_->use_points) {
    sub_points_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/input/points_no_ground", sensor_qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { points_ = std::move(msg); });
  }
  if (param_->use_objects) {
    sub_objects_ = create_subscription<PredictedObjects>(
      "~/input/objects", param_->continuous_update ? sensor_qos : rclcpp::QoS(1),
      [this](PredictedObjects::ConstSharedPtr msg) { objects_ = std::move(msg); });
  }
  if (param_->continuous_update && param_->use_perception_grid_fallback) {
    sub_grid_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "~/input/perception_grid", sensor_qos,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { perception_grid_ = std::move(msg); });
  }

  // Publishers
  pub_costmap_ = this->create_publisher<grid_map_msgs::msg::GridMap>("~/output/grid_map", 1);
  pub_occupancy_grid_ =
    this->create_publisher<nav_msgs::msg::OccupancyGrid>("~/output/occupancy_grid", 1);
  pub_processing_time_ =
    create_publisher<autoware_utils::ProcessingTimeDetail>("processing_time", 1);
  time_keeper_ = std::make_shared<autoware_utils::TimeKeeper>(pub_processing_time_);
  pub_processing_time_ms_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "~/debug/processing_time_ms", 1);

  // Timer
  const auto period_ns = rclcpp::Rate(param_->update_rate).period();
  timer_ =
    rclcpp::create_timer(this, get_clock(), period_ns, std::bind(&CostmapGenerator::onTimer, this));

  // Initialize
  initGridmap();
  const auto mode = param_->continuous_update
                      ? "continuous"
                      : (param_->activate_by_scenario ? "parking scenario" : "inside parking lot");
  RCLCPP_INFO(
    get_logger(), "Local costmap V7 mode=%s rate=%.1f Hz output=%s grid_map=%s",
    mode, param_->update_rate, pub_occupancy_grid_->get_topic_name(), pub_costmap_->get_topic_name());
  RCLCPP_INFO(
    get_logger(), "Local costmap inputs: points=%s objects=%s grid_fallback=%s lanelet=%s",
    sub_points_ ? sub_points_->get_topic_name() : "off",
    sub_objects_ ? sub_objects_->get_topic_name() : "off",
    sub_grid_ ? sub_grid_->get_topic_name() : "off", sub_lanelet_bin_map_->get_topic_name());
}

void CostmapGenerator::loadRoadAreasFromLaneletMap(
  const lanelet::LaneletMapPtr lanelet_map,
  std::vector<geometry_msgs::msg::Polygon> & area_polygons)
{
  // use all lanelets in map of subtype road to give way area
  lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map);
  lanelet::ConstLanelets road_lanelets = lanelet::utils::query::roadLanelets(all_lanelets);

  // convert lanelets to polygons and put into area_points array
  for (const auto & ll : road_lanelets) {
    geometry_msgs::msg::Polygon poly;
    for (const auto & p : ll.polygon3d().basicPolygon()) {
      const auto pt = experimental::lanelet2_utils::to_ros(p);
      poly.points.push_back(
        geometry_msgs::build<geometry_msgs::msg::Point32>().x(pt.x).y(pt.y).z(pt.z));
    }
    area_polygons.push_back(poly);
  }
}

void CostmapGenerator::loadParkingAreasFromLaneletMap(
  const lanelet::LaneletMapPtr lanelet_map,
  std::vector<geometry_msgs::msg::Polygon> & area_polygons)
{
  // Parking lots
  auto toGeomMsgPoly =
    [](const lanelet::ConstPolygon3d & ll_poly, geometry_msgs::msg::Polygon * geom_poly) {
      geom_poly->points.clear();
      geom_poly->points.reserve(ll_poly.size());
      for (const auto & ll_pt : ll_poly) {
        const auto geom_pt = experimental::lanelet2_utils::to_ros(ll_pt.basicPoint());
        geom_poly->points.push_back(
          geometry_msgs::build<geometry_msgs::msg::Point32>()
            .x(static_cast<float>(geom_pt.x))
            .y(static_cast<float>(geom_pt.y))
            .z(static_cast<float>(geom_pt.z)));
      }
    };

  lanelet::ConstPolygons3d all_parking_lots = lanelet::utils::query::getAllParkingLots(lanelet_map);
  for (const auto & ll_poly : all_parking_lots) {
    geometry_msgs::msg::Polygon poly;
    toGeomMsgPoly(ll_poly, &poly);
    area_polygons.push_back(poly);
  }

  // Parking spaces
  lanelet::ConstLineStrings3d all_parking_spaces =
    lanelet::utils::query::getAllParkingSpaces(lanelet_map);
  for (const auto & parking_space : all_parking_spaces) {
    lanelet::ConstPolygon3d ll_poly;
    lanelet::utils::lineStringWithWidthToPolygon(parking_space, &ll_poly);
    geometry_msgs::msg::Polygon poly;
    toGeomMsgPoly(ll_poly, &poly);
    area_polygons.push_back(poly);
  }
}

void CostmapGenerator::onLaneletMapBin(
  const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg)
{
  lanelet_map_ = autoware::experimental::lanelet2_utils::remove_const(
    autoware::experimental::lanelet2_utils::from_autoware_map_msgs(*msg));

  primitives_polygons_.clear();
  costmap_[LayerName::primitives].setConstant(param_->grid_min_value);
  if (param_->use_wayarea) {
    loadRoadAreasFromLaneletMap(lanelet_map_, primitives_polygons_);
  }

  if (param_->use_parkinglot) {
    loadParkingAreasFromLaneletMap(lanelet_map_, primitives_polygons_);
  }
  RCLCPP_INFO(get_logger(), "Local costmap loaded %zu area polygons", primitives_polygons_.size());
}

void CostmapGenerator::set_current_pose()
{
  current_pose_ = getCurrentPose(tf_buffer_, this->get_logger(), this->get_clock());
}

bool CostmapGenerator::isFresh(
  const std_msgs::msg::Header & header, const rclcpp::Time & stamp) const
{
  if (header.frame_id.empty() || header.stamp.sec < 0) return false;
  const rclcpp::Time observed(header.stamp, stamp.get_clock_type());
  return observed.nanoseconds() > 0 &&
         std::abs((stamp - observed).seconds()) <= param_->input_timeout_sec;
}

bool CostmapGenerator::projectPerceptionGrid(const rclcpp::Time & stamp)
{
  if (!perception_grid_ || !isFresh(perception_grid_->header, stamp)) return false;
  const auto & grid = *perception_grid_;
  const auto & info = grid.info;
  const auto & q = info.origin.orientation;
  if (
    grid.header.frame_id != param_->costmap_frame ||
    !(std::abs(q.x) < 1e-6 && std::abs(q.y) < 1e-6 && std::abs(q.z) < 1e-6 &&
      std::abs(std::abs(q.w) - 1.0) < 1e-6)) {
    return false;
  }
  const PerceptionGridView view{
    info.width, info.height, info.resolution, info.origin.position.x, info.origin.position.y,
    grid.data};
  return view.project(
    costmap_[LayerName::perception], costmap_.getPosition().x(), costmap_.getPosition().y(),
    costmap_.getResolution(), param_->grid_min_value, param_->grid_max_value);
}

bool CostmapGenerator::updateDynamicLayers(const double vehicle_z, const rclcpp::Time & stamp)
{
  const bool live = param_->continuous_update;
  const auto update = [&](const char * layer, bool enabled, const auto & msg, auto generate) {
    if (!enabled) return true;
    if (live) costmap_[layer].setConstant(param_->grid_min_value);
    if (!msg || (live && !isFresh(msg->header, stamp))) return !live;
    try {
      autoware_utils::ScopedTimeTrack st(layer, *time_keeper_);
      costmap_[layer] = generate();
      return true;
    } catch (const tf2::TransformException & ex) {
      if (!live) throw;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Local costmap %s transform unavailable: %s", layer,
        ex.what());
      return false;
    }
  };
  const bool points_ok = update(LayerName::points, param_->use_points, points_, [&]() {
    return generatePointsCostmap(points_, vehicle_z);
  });
  const bool objects_ok = update(LayerName::objects, param_->use_objects, objects_, [&]() {
    return generateObjectsCostmap(objects_);
  });
  if (sub_grid_) costmap_[LayerName::perception].setConstant(param_->grid_min_value);
  if (points_ok && objects_ok) return true;

  // Never silently drop a required obstacle layer or rebroadcast the last local map.
  if (!sub_grid_ || !projectPerceptionGrid(stamp)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Local costmap paused: points_ok=%d objects_ok=%d grid=%s (need fresh aligned coverage)",
      points_ok, objects_ok, sub_grid_ ? (perception_grid_ ? "invalid/stale" : "missing") : "off");
    return false;
  }
  ++grid_fallback_count_;
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "Local costmap using perception grid: points_ok=%d objects_ok=%d", points_ok, objects_ok);
  return true;
}

void CostmapGenerator::onTimer()
{
  if (!param_->continuous_update && param_->activate_by_scenario) {
    scenario_ = sub_scenario_.take_data();
  }

  autoware_utils::ScopedTimeTrack scoped_time_track(__func__, *time_keeper_);
  stop_watch.tic();

  if (!param_->continuous_update && !param_->activate_by_scenario) set_current_pose();

  if (!isActive()) {
    if (param_->continuous_update) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Local costmap waiting for %s",
        sub_lanelet_bin_map_->get_topic_name());
    }
    // Publish ProcessingTime
    autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
    processing_time_msg.stamp = get_clock()->now();
    processing_time_msg.data = stop_watch.toc();
    pub_processing_time_ms_->publish(processing_time_msg);
    return;
  }

  try {
    updateCostmap();
  } catch (const tf2::TransformException & ex) {
    // Discard the whole update if any layer lacks its transform.
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Local costmap waiting for TF: %s", ex.what());
  }
}

void CostmapGenerator::updateCostmap()
{
  geometry_msgs::msg::TransformStamped tf;
  {
    autoware_utils::ScopedTimeTrack st("lookupTransform", *time_keeper_);
    tf =
      tf_buffer_.lookupTransform(param_->costmap_frame, param_->vehicle_frame, tf2::TimePointZero);
  }
  if (param_->continuous_update) {
    const auto stamp = now();
    const double age = (stamp - rclcpp::Time(tf.header.stamp, stamp.get_clock_type())).seconds();
    if (std::abs(age) > param_->input_timeout_sec) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Local costmap waiting for fresh %s <- %s TF (age=%.3f s)",
        param_->costmap_frame.c_str(), param_->vehicle_frame.c_str(), age);
      return;
    }
  }

  set_grid_center(tf);

  if ((param_->use_wayarea || param_->use_parkinglot) && lanelet_map_) {
    autoware_utils::ScopedTimeTrack st("generatePrimitivesCostmap()", *time_keeper_);
    costmap_[LayerName::primitives] = generatePrimitivesCostmap();
  }

  if (!updateDynamicLayers(tf.transform.translation.z, now())) return;

  {
    autoware_utils::ScopedTimeTrack st("generateCombinedCostmap()", *time_keeper_);
    costmap_[LayerName::combined] = generateCombinedCostmap();
  }

  publishCostmap(costmap_, tf);
}

void CostmapGenerator::set_grid_center(const geometry_msgs::msg::TransformStamped & tf)
{
  const auto cur_pos = costmap_.getPosition();
  const grid_map::Position ref_pos(tf.transform.translation.x, tf.transform.translation.y);
  const auto disp = ref_pos - cur_pos;
  const auto resolution = costmap_.getResolution();
  const grid_map::Position offset(
    std::round(disp.x() / resolution) * resolution, std::round(disp.y() / resolution) * resolution);
  costmap_.setPosition(cur_pos + offset);
}

bool CostmapGenerator::isActive()
{
  if (param_->continuous_update) {
    return lanelet_map_ || (!param_->use_wayarea && !param_->use_parkinglot);
  }

  if (!lanelet_map_) {
    return false;
  }

  if (param_->activate_by_scenario) {
    if (!scenario_) return false;
    const auto & s = scenario_->activating_scenarios;
    return std::any_of(s.begin(), s.end(), [](const auto scenario) {
      return scenario == autoware_internal_planning_msgs::msg::Scenario::PARKING;
    });
  }

  if (!current_pose_) return false;
  return isInParkingLot(lanelet_map_, current_pose_->pose);
}

void CostmapGenerator::initGridmap()
{
  costmap_.setFrameId(param_->costmap_frame);
  costmap_.setGeometry(
    grid_map::Length(param_->grid_length_x, param_->grid_length_y), param_->grid_resolution,
    grid_map::Position(param_->grid_position_x, param_->grid_position_y));

  costmap_.add(LayerName::points, param_->grid_min_value);
  costmap_.add(LayerName::objects, param_->grid_min_value);
  costmap_.add(LayerName::primitives, param_->grid_min_value);
  if (sub_grid_) costmap_.add(LayerName::perception, param_->grid_min_value);
  costmap_.add(LayerName::combined, param_->grid_min_value);
}

grid_map::Matrix CostmapGenerator::generatePointsCostmap(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & in_points, const double vehicle_to_map_z)
{
  // The live cloud represents a past scan, even when the vehicle is moving.
  const auto scan_stamp = param_->continuous_update ? rclcpp::Time(in_points->header.stamp)
                                                    : rclcpp::Time(0, 0, RCL_ROS_TIME);
  const auto points2costmap =
    tf_buffer_.lookupTransform(param_->costmap_frame, in_points->header.frame_id, scan_stamp);

  const auto transformed_points = getTransformedPointCloud(*in_points, points2costmap.transform);

  const auto maximum_height_thres = param_->maximum_lidar_height_thres + vehicle_to_map_z;
  const auto minimum_height_thres = param_->minimum_lidar_height_thres + vehicle_to_map_z;
  grid_map::Matrix points_costmap = points2costmap_.makeCostmapFromPoints(
    maximum_height_thres, minimum_height_thres, param_->grid_min_value, param_->grid_max_value,
    costmap_, LayerName::points, transformed_points);

  return points_costmap;
}

PredictedObjects::ConstSharedPtr transformObjects(
  const tf2_ros::Buffer & tf_buffer, const PredictedObjects::ConstSharedPtr in_objects,
  const std::string & target_frame_id, const rclcpp::Time & stamp)
{
  if (in_objects->header.frame_id == target_frame_id) return in_objects;
  auto objects = std::make_shared<PredictedObjects>();
  *objects = *in_objects;
  objects->header.frame_id = target_frame_id;

  const auto objects2costmap =
    tf_buffer.lookupTransform(target_frame_id, in_objects->header.frame_id, stamp);

  for (auto & object : objects->objects) {
    geometry_msgs::msg::PoseStamped output_stamped;
    geometry_msgs::msg::PoseStamped input_stamped;
    input_stamped.pose = object.kinematics.initial_pose_with_covariance.pose;
    tf2::doTransform(input_stamped, output_stamped, objects2costmap);
    object.kinematics.initial_pose_with_covariance.pose = output_stamped.pose;
  }

  return PredictedObjects::ConstSharedPtr(objects);
}

grid_map::Matrix CostmapGenerator::generateObjectsCostmap(
  const PredictedObjects::ConstSharedPtr in_objects)
{
  const auto stamp = param_->continuous_update ? rclcpp::Time(in_objects->header.stamp)
                                               : rclcpp::Time(0, 0, RCL_ROS_TIME);
  const auto transformed_objects =
    transformObjects(tf_buffer_, in_objects, param_->costmap_frame, stamp);

  grid_map::Matrix objects_costmap = objects2costmap_.makeCostmapFromObjects(
    costmap_, param_->expand_polygon_size, param_->size_of_expansion_kernel, transformed_objects);

  return objects_costmap;
}

grid_map::Matrix CostmapGenerator::generatePrimitivesCostmap()
{
  grid_map::GridMap lanelet2_costmap = costmap_;
  if (primitives_polygons_.empty()) {
    return lanelet2_costmap[LayerName::primitives];
  }

  const bool same_frame = param_->costmap_frame == param_->map_frame;
  std::vector<geometry_msgs::msg::Polygon> transformed_primitives;
  if (!same_frame) {
    const auto tf =
      tf_buffer_.lookupTransform(param_->costmap_frame, param_->map_frame, tf2::TimePointZero);
    transformed_primitives = getTransformedPrimitives(primitives_polygons_, tf);
  }

  object_map::fill_polygon_areas(
    lanelet2_costmap, same_frame ? primitives_polygons_ : transformed_primitives,
    LayerName::primitives, param_->grid_max_value, param_->grid_min_value);

  return lanelet2_costmap[LayerName::primitives];
}

grid_map::Matrix CostmapGenerator::generateCombinedCostmap()
{
  // assuming combined_costmap is calculated by element wise max operation
  grid_map::GridMap combined_costmap = costmap_;

  combined_costmap[LayerName::combined].setConstant(param_->grid_min_value);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::points]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::primitives]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::objects]);

  if (sub_grid_) {
    combined_costmap[LayerName::combined] =
      combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::perception]);
  }

  return combined_costmap[LayerName::combined];
}

void CostmapGenerator::publishCostmap(
  const grid_map::GridMap & costmap, const geometry_msgs::msg::TransformStamped & tf)
{
  // Set header
  std_msgs::msg::Header header;
  header.frame_id = param_->costmap_frame;
  header.stamp = this->now();

  // Publish OccupancyGrid
  nav_msgs::msg::OccupancyGrid out_occupancy_grid;
  grid_map::GridMapRosConverter::toOccupancyGrid(
    costmap, LayerName::combined, param_->grid_min_value, param_->grid_max_value,
    out_occupancy_grid);
  out_occupancy_grid.header = header;
  out_occupancy_grid.info.origin.position.z = tf.transform.translation.z;
  pub_occupancy_grid_->publish(out_occupancy_grid);

  // Publish GridMap
  auto out_gridmap_msg = grid_map::GridMapRosConverter::toMessage(costmap);
  out_gridmap_msg->header = header;
  out_gridmap_msg->info.pose.position.z = tf.transform.translation.z;
  pub_costmap_->publish(*out_gridmap_msg);
  RCLCPP_INFO_ONCE(
    get_logger(), "Published local costmaps %s and %s (%u x %u, %.3f m/cell, frame=%s)",
    pub_occupancy_grid_->get_topic_name(), pub_costmap_->get_topic_name(),
    out_occupancy_grid.info.width, out_occupancy_grid.info.height,
    out_occupancy_grid.info.resolution, header.frame_id.c_str());

  if (param_->continuous_update) {
    const auto tick = std::chrono::steady_clock::now();
    if (last_publish_ == std::chrono::steady_clock::time_point{}) {
      rate_start_ = tick;
    } else {
      ++published_intervals_;
      const auto gap = std::chrono::duration<double, std::milli>(tick - last_publish_).count();
      max_gap_ms_ = std::max(max_gap_ms_, gap);
      const double elapsed = std::chrono::duration<double>(tick - rate_start_).count();
      if (elapsed >= 5.0) {
        RCLCPP_INFO(
          get_logger(), "Local costmap rates: output_hz=%.2f max_gap_ms=%.1f grid_fallback=%zu readers=%zu",
          static_cast<double>(published_intervals_) / elapsed, max_gap_ms_, grid_fallback_count_,
          pub_occupancy_grid_->get_subscription_count());
        rate_start_ = tick;
        published_intervals_ = 0;
        grid_fallback_count_ = 0;
        max_gap_ms_ = 0.0;
      }
    }
    last_publish_ = tick;
  }

  // Publish ProcessingTime
  autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
  processing_time_msg.stamp = get_clock()->now();
  processing_time_msg.data = stop_watch.toc();
  pub_processing_time_ms_->publish(processing_time_msg);
}
}  // namespace autoware::costmap_generator

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::costmap_generator::CostmapGenerator)
