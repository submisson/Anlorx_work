// Copyright 2021 Tier IV, Inc. All rights reserved.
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

#include "autoware/trajectory_follower_node/controller_node.hpp"

#include "autoware/mpc_lateral_controller/mpc_lateral_controller.hpp"
#include "autoware/pid_longitudinal_controller/pid_longitudinal_controller.hpp"
#include "autoware/pure_pursuit/autoware_pure_pursuit_lateral_controller.hpp"
#include "autoware_utils/ros/marker_helper.hpp"

#include <autoware/trajectory_follower_base/lateral_controller_base.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
template <typename T>
std::vector<T> resampleHorizonByZeroOrderHold(
  const std::vector<T> & original_horizon, const double original_time_step_ms,
  const double new_time_step_ms)
{
  std::vector<T> resampled_horizon{};
  const size_t step_factor = static_cast<size_t>(original_time_step_ms / new_time_step_ms);
  const size_t resampled_size = original_horizon.size() * step_factor;
  resampled_horizon.reserve(resampled_size);
  for (const auto & command : original_horizon) {
    for (size_t i = 0; i < step_factor; ++i) {
      resampled_horizon.push_back(command);
    }
  }
  return resampled_horizon;
}
}  // namespace

namespace autoware::motion::control::trajectory_follower_node
{
Controller::Controller(const rclcpp::NodeOptions & node_options) : Node("controller", node_options)
{
  using std::placeholders::_1;

  const auto info = autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
  wheel_base_ = info.wheel_base_m;
  steer_limit_ = info.max_steer_angle_rad;
  body_ = {info.max_longitudinal_offset_m,info.baseToRear(),info.max_lateral_offset_m,
           -info.min_lateral_offset_m,wheel_base_,steer_limit_,0.10};
  const auto convert_grid = [](Grid::ConstSharedPtr msg,int lethal) {
    auto grid = std::make_shared<anlorx::Grid>();
    if (msg->header.frame_id!="map" || !validOrientation(msg->info.origin.orientation))
      return std::shared_ptr<anlorx::Grid>{};
    const auto & origin = msg->info.origin;
    grid->origin = {origin.position.x,origin.position.y,tf2::getYaw(origin.orientation)};
    grid->width = int(msg->info.width);
    grid->height = int(msg->info.height);
    grid->res = msg->info.resolution;
    grid->data = msg->data;
    grid->lethal = lethal;
    try {grid->prepare();} catch (const std::invalid_argument &) {grid.reset();}
    return grid;
  };
  sub_grid_ = create_subscription<Grid>(
    "/perception/occupancy_grid_map/map", rclcpp::QoS(1).best_effort(),
    [this,convert_grid](Grid::ConstSharedPtr msg) {
      grid_ = msg;
      occupancy_ = convert_grid(msg,65);
    });
  const auto durable = rclcpp::QoS(1).transient_local();
  global_sub_ = create_subscription<Grid>(
    "/map/global_costmap", durable,
    [this,convert_grid](Grid::ConstSharedPtr msg) {global_=convert_grid(msg,100);});
  task_sub_ = create_subscription<Task>(
    "/planning/anlorx/active_task", durable, [this](Task::ConstSharedPtr msg) {
      task_=msg;
      plan_.reset();
      terminal_.reset();
      in_terminal_zone_=false;
    });
  plan_sub_ = create_subscription<Plan>(
    "/planning/anlorx/plan",1,[this](Plan::ConstSharedPtr msg){plan_=msg;});
  sub_goal_ = create_subscription<Goal>(
    "/planning/mission_planning/anlorx_goal", durable, [this](Goal::ConstSharedPtr msg) {
      goal_ = msg;
      terminal_.reset();
      in_terminal_zone_ = false;
    });
  sub_route_ = create_subscription<Route>(
    "/planning/mission_planning/route", durable,
    [this](Route::ConstSharedPtr msg) { route_ = msg; });
  sub_route_state_ = create_subscription<RouteState>(
    "/planning/mission_planning/state", durable,
    [this](RouteState::ConstSharedPtr msg) { route_state_ = msg; });
  sub_wheels_ = create_subscription<Velocity>(
    "/vehicle/status/velocity_status", 1,
    [this](Velocity::ConstSharedPtr msg) { wheels_ = msg; });
  sub_scenario_ = create_subscription<Scenario>(
    "/planning/scenario_planning/scenario", 1, [this](Scenario::ConstSharedPtr msg) {
      scenario_ = msg;
      scenario_time_ = now();
    });

  ctrl_period_ = declare_parameter<double>("ctrl_period");
  terminal_prediction_pub_ = create_publisher<autoware_planning_msgs::msg::Trajectory>(
    "~/output/predicted_trajectory", 1);
  timeout_thr_sec_ = declare_parameter<double>("timeout_thr_sec");
  cyclic_message_timeout_thr_sec_ = declare_parameter<double>("cyclic_message_timeout_thr_sec");
  // NOTE: It is possible that using control_horizon could be expected to enhance performance,
  // but it is not a formal interface topic, only an experimental one.
  // So it is disabled by default.
  enable_control_cmd_horizon_pub_ =
    declare_parameter<bool>("enable_control_cmd_horizon_pub", false);

  diag_updater_->setHardwareID("trajectory_follower_node");
  diag_updater_->add("incoming_message_timeout", this, &Controller::check_cyclic_message_timeout);

  const auto lateral_controller_mode =
    getLateralControllerMode(declare_parameter<std::string>("lateral_controller_mode"));
  switch (lateral_controller_mode) {
    case LateralControllerMode::MPC: {
      lateral_controller_ =
        std::make_shared<mpc_lateral_controller::MpcLateralController>(*this, diag_updater_);
      break;
    }
    case LateralControllerMode::PURE_PURSUIT: {
      lateral_controller_ =
        std::make_shared<autoware::pure_pursuit::PurePursuitLateralController>(*this);
      break;
    }
    default:
      throw std::domain_error("[LateralController] invalid algorithm");
  }

  const auto longitudinal_controller_mode =
    getLongitudinalControllerMode(declare_parameter<std::string>("longitudinal_controller_mode"));
  switch (longitudinal_controller_mode) {
    case LongitudinalControllerMode::PID: {
      longitudinal_controller_ =
        std::make_shared<pid_longitudinal_controller::PidLongitudinalController>(
          *this, diag_updater_);
      break;
    }
    default:
      throw std::domain_error("[LongitudinalController] invalid algorithm");
  }

  control_cmd_pub_ = create_publisher<anlorx_control_msgs::msg::AnlorxControl>(
    "~/output/control_cmd", rclcpp::QoS{1}.transient_local());
  pub_processing_time_lat_ms_ =
    create_publisher<Float64Stamped>("~/lateral/debug/processing_time_ms", 1);
  pub_processing_time_lon_ms_ =
    create_publisher<Float64Stamped>("~/longitudinal/debug/processing_time_ms", 1);
  debug_marker_pub_ =
    create_publisher<visualization_msgs::msg::MarkerArray>("~/output/debug_marker", rclcpp::QoS{1});

  sub_steering_offset_update_ =
    create_subscription<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "~/input/steering_offset_update", rclcpp::QoS{1}.transient_local(),
      [this](const autoware_internal_debug_msgs::msg::Float32Stamped::ConstSharedPtr msg) {
        lateral_controller_->set_steering_offset(static_cast<double>(msg->data));
      });

  if (enable_control_cmd_horizon_pub_) {
    control_cmd_horizon_pub_ = create_publisher<anlorx_control_msgs::msg::AnlorxControlHorizon>(
      "~/debug/control_cmd_horizon", 1);
  }

  // Timer
  {
    const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(ctrl_period_));
    timer_control_ = rclcpp::create_timer(
      this, get_clock(), period_ns, std::bind(&Controller::callbackTimerControl, this));
  }

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);

  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

Controller::LateralControllerMode Controller::getLateralControllerMode(
  const std::string & controller_mode) const
{
  if (controller_mode == "mpc") return LateralControllerMode::MPC;
  if (controller_mode == "pure_pursuit") return LateralControllerMode::PURE_PURSUIT;

  return LateralControllerMode::INVALID;
}

Controller::LongitudinalControllerMode Controller::getLongitudinalControllerMode(
  const std::string & controller_mode) const
{
  if (controller_mode == "pid") return LongitudinalControllerMode::PID;

  return LongitudinalControllerMode::INVALID;
}

void Controller::check_cyclic_message_timeout(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  const auto traj_timestamp = sub_ref_path_.last_taken_data_timestamp();

  if (!traj_timestamp) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "timeout");
    stat.add("trajectory", "no message received");
    return;
  }

  const auto elapsed = (this->now() - traj_timestamp.value()).seconds();
  if (elapsed > cyclic_message_timeout_thr_sec_) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "timeout");
    stat.add("trajectory", "timeout (elapsed: " + std::to_string(elapsed) + " sec)");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "OK");
    stat.add("trajectory", "OK");
  }
}

bool Controller::processData(rclcpp::Clock & clock)
{
  bool is_ready = true;

  const auto & logData = [&clock, this](const std::string & data_type) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), clock, logger_throttle_interval, "Waiting for %s data", data_type.c_str());
  };

  const auto & getData = [&logData](auto & dest, auto & sub, const std::string & data_type = "") {
    const auto temp = sub.take_data();
    if (temp) {
      dest = temp;
      return true;
    }
    if (!data_type.empty()) logData(data_type);
    return false;
  };

  is_ready &= getData(current_accel_ptr_, sub_accel_, "acceleration");
  is_ready &= getData(current_steering_ptr_, sub_steering_, "steering");
  is_ready &= getData(current_trajectory_ptr_, sub_ref_path_, "trajectory");
  is_ready &= getData(current_odometry_ptr_, sub_odometry_, "odometry");
  is_ready &= getData(current_operation_mode_ptr_, sub_operation_mode_, "operation mode");

  return is_ready;
}

bool Controller::isTimeOut(
  const trajectory_follower::LongitudinalOutput & lon_out,
  const trajectory_follower::LateralOutput & lat_out)
{
  const auto now = this->now();
  if ((now - lat_out.control_cmd.stamp).seconds() > timeout_thr_sec_) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000 /*ms*/,
      "Lateral control command too old, control_cmd will not be published.");
    return true;
  }
  if ((now - lon_out.control_cmd.stamp).seconds() > timeout_thr_sec_) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000 /*ms*/,
      "Longitudinal control command too old, control_cmd will not be published.");
    return true;
  }
  return false;
}

boost::optional<trajectory_follower::InputData> Controller::createInputData(rclcpp::Clock & clock)
{
  if (!processData(clock)) {
    return {};
  }

  trajectory_follower::InputData input_data;
  input_data.current_trajectory = *current_trajectory_ptr_;
  input_data.current_odometry = *current_odometry_ptr_;
  input_data.current_steering = *current_steering_ptr_;
  input_data.current_accel = *current_accel_ptr_;
  input_data.current_operation_mode = *current_operation_mode_ptr_;

  return input_data;
}

bool Controller::applyTask(Command & out)
{
  if (!task_) return false;
  const rclcpp::Time time(out.stamp);
  const auto fresh = [&time](const rclcpp::Time & stamp, double timeout) {
    const double age = (time-stamp).seconds();
    return age >= 0. && age < timeout;
  };
  if (!route_state_ || route_state_->state!=RouteState::SET) return true;
  if (task_->kind==Task::INACTIVE) {
    if (!plan_ || plan_->phase!="NATIVE_READY" || plan_->uuid!=task_->uuid ||
        !fresh(plan_->header.stamp,0.2) || rclcpp::Time(plan_->header.stamp)<task_->header.stamp ||
        !std::isfinite(plan_->right_extent_m)) return true;
    if (plan_->right_extent_m>body_.right+0.001) {
      if (!occupancy_ || !grid_ || !fresh(grid_->header.stamp,0.45) ||
          !fresh(current_odometry_ptr_->header.stamp,0.2)) return true;
      auto loaded=body_;
      loaded.right=plan_->right_extent_m;
      const anlorx::Scene scene{global_?*global_:*occupancy_,global_?occupancy_.get():nullptr,loaded};
      const auto & pose=current_odometry_ptr_->pose.pose;
      const auto & twist=current_odometry_ptr_->twist.twist;
      const double speed=twist.linear.x;
      if (!validOrientation(pose.orientation) || !std::isfinite(speed+twist.angular.z) ||
          std::abs(speed)>30. || std::abs(twist.angular.z)>4.) return true;
      const anlorx::Pose p{pose.position.x,pose.position.y,tf2::getYaw(pose.orientation)};
      const double k=std::abs(speed)>0.02?twist.angular.z/speed:0.;
      const double travel=speed*0.2+speed*std::abs(speed)/1.2;
      if (scene.gap(p)<0. || !scene.sweep(p,travel,k)) return true;
    }
    return !route_ || !goal_ || task_->header.frame_id.empty() ||
      route_->uuid!=task_->uuid || goal_->uuid!=task_->uuid ||
      rclcpp::Time(current_trajectory_ptr_->header.stamp)<task_->header.stamp ||
      !scenario_ || !scenario_time_ || !fresh(*scenario_time_,0.5) ||
      scenario_->current_scenario.rfind("anlorx_",0)==0;
  }
  const auto & op=*current_operation_mode_ptr_;
  if (!plan_ || task_->uuid!=plan_->uuid || plan_->header.frame_id!="map" ||
      rclcpp::Time(route_state_->stamp)<task_->header.stamp ||
      current_trajectory_ptr_->header.frame_id!="map" ||
      current_odometry_ptr_->header.frame_id!="map" ||
      rclcpp::Time(plan_->header.stamp)<task_->header.stamp || !fresh(plan_->header.stamp,0.15) ||
      plan_->command.stamp!=plan_->header.stamp || !fresh(current_trajectory_ptr_->header.stamp,0.20) ||
      !fresh(current_odometry_ptr_->header.stamp,0.20) || !wheels_ ||
      wheels_->header.frame_id!="base_link" || !fresh(wheels_->header.stamp,0.20) ||
      !fresh(current_steering_ptr_->stamp,0.20) ||
      op.mode!=OperationModeState::AUTONOMOUS || !op.is_autoware_control_enabled ||
      op.is_in_transition || !scenario_time_ || !fresh(*scenario_time_,0.5)) return true;
  const std::string expected=task_->kind==Task::GRID?"anlorx_grid":
    (task_->kind==Task::PICK?"anlorx_pick":"anlorx_drop");
  if (!scenario_ || scenario_->current_scenario!=expected) return true;
  const auto & c=plan_->command;
  if (c.mode==Command::CRAB && (task_->kind==Task::GRID ||
      (plan_->phase!="INSERT" && plan_->phase!="RETREAT"))) return true;
  if (c.mode==Command::ROTATE && plan_->phase!="ROTATE") return true;
  if (c.fork_request!=Command::FORK_DISABLED &&
      (task_->kind==Task::GRID || c.mode!=Command::ACKERMANN ||
       c.longitudinal.velocity!=0.F || c.lateral_velocity_mps!=0.F || c.yaw_rate_radps!=0.F ||
       (plan_->phase!="LEVEL" && plan_->phase!="EXTEND" && plan_->phase!="TRANSFER" &&
        plan_->phase!="RETRACT" && plan_->phase!="STOW"))) return true;
  out=c;
  out.stamp=time;
  return true;
}

bool Controller::applyTerminalControl(Command & out)
{
  if (!goal_ || !goal_->enabled) return false;
  const auto & odom = *current_odometry_ptr_;
  const auto & pose = odom.pose.pose;
  const auto & target = goal_->target_goal;
  const auto distance_to_goal = [&target](const auto & position) {
    return std::hypot(target.position.x - position.x, target.position.y - position.y);
  };
  const auto distance = distance_to_goal(pose.position);
  const rclcpp::Time time(out.stamp);
  const auto fresh = [&time](const rclcpp::Time & stamp, double timeout) {
    const double age = (time - stamp).seconds();
    return age >= 0.0 && age < timeout;
  };
  if (
    scenario_ && scenario_time_ && fresh(*scenario_time_, 0.5) &&
    scenario_->current_scenario == Scenario::PARKING) {
    terminal_.reset();
    in_terminal_zone_ = false;
    return false;
  }
  if (!in_terminal_zone_ && distance > 0.8) return false;

  const auto & trajectory = *current_trajectory_ptr_;
  const auto & points = trajectory.points;
  const auto & operation = *current_operation_mode_ptr_;
  const auto hold = [this]() {
    terminal_.interrupt();
    return true;
  };
  if (
    !route_ || route_->uuid != goal_->uuid || route_->header.stamp != goal_->header.stamp ||
    !route_state_ || route_state_->state != RouteState::SET || !scenario_time_ ||
    !fresh(*scenario_time_, 0.5) || scenario_->current_scenario != Scenario::LANEDRIVING ||
    operation.mode != OperationModeState::AUTONOMOUS || !operation.is_autoware_control_enabled ||
    operation.is_in_transition || !wheels_ || wheels_->header.frame_id != "base_link" ||
    !fresh(wheels_->header.stamp, 0.2) || !validOrientation(pose.orientation) ||
    !validOrientation(target.orientation) ||
    !fresh(odom.header.stamp, 0.2) || !fresh(current_steering_ptr_->stamp, 0.2) ||
    !fresh(trajectory.header.stamp, 0.5) || odom.header.frame_id != goal_->header.frame_id ||
    trajectory.header.frame_id != goal_->header.frame_id ||
    route_->header.frame_id != goal_->header.frame_id ||
    !(distance_to_goal(route_->goal_pose.position) <= 1.e-4) ||
    !(distance <= 0.8) || !(goal_->position_tolerance_m > 0 && goal_->position_tolerance_m <= 0.03)) {
    return hold();
  }

  const auto limit =
    approachSpeedLimit(points, pose.position, target.position, goal_->position_tolerance_m);
  if (!limit) {
    return in_terminal_zone_ || distance <= goal_->position_tolerance_m ? hold() : false;
  }

  const auto & twist = odom.twist.twist;
  if (!std::isfinite(
        twist.linear.x + twist.linear.y + twist.angular.z + wheels_->longitudinal_velocity +
        wheels_->lateral_velocity + wheels_->heading_rate)) return hold();
  const double speed = std::max(
    std::hypot(twist.linear.x, twist.linear.y),
    std::hypot(double(wheels_->longitudinal_velocity), double(wheels_->lateral_velocity)));
  // Leave braking to the longitudinal controller until the handoff is slow enough.
  if (!in_terminal_zone_ && speed > 0.25 && distance > goal_->position_tolerance_m) return false;
  in_terminal_zone_ = true;
  if (speed > 0.30) return hold();
  const double yaw = tf2::getYaw(pose.orientation);
  const double dx = target.position.x - pose.position.x;
  const double dy = target.position.y - pose.position.y;
  const double error = tf2::getYaw(target.orientation) - yaw;
  const auto motion = terminal_.step(
    time.seconds(), dx * std::cos(yaw) + dy * std::sin(yaw),
    dy * std::cos(yaw) - dx * std::sin(yaw), error,
    speed, std::max(std::abs(twist.angular.z), std::abs(double(wheels_->heading_rate))),
    goal_->position_tolerance_m, goal_->yaw_tolerance_rad, wheel_base_, steer_limit_, *limit);
  out.mode = motion.rotating ? Command::ROTATE : Command::ACKERMANN;
  out.longitudinal.velocity = static_cast<float>(motion.velocity);
  out.lateral.virtual_steering_angle_rad = static_cast<float>(motion.steering);
  if (motion.rotating && motion.yaw_rate != 0.0) {
    if (!occupancy_ || !grid_ || !fresh(grid_->header.stamp,0.5)) return hold();
    auto envelope=body_;
    if (plan_) envelope.right=std::max(envelope.right,plan_->right_extent_m);
    const anlorx::Scene scene{global_ ? *global_ : *occupancy_, global_ ? occupancy_.get() : nullptr,envelope};
    const double actual=std::abs(twist.angular.z)>std::abs(wheels_->heading_rate)?
      twist.angular.z:wheels_->heading_rate;
    out.yaw_rate_radps = static_cast<float>(anlorx::turnRate(
      scene,{pose.position.x,pose.position.y,yaw},yaw+error,actual,ctrl_period_,
      goal_->yaw_tolerance_rad));
  }
  return true;
}

void Controller::publishTerminalControl(const Command & command)
{
  // Keep the validator and collision monitors on the motion actually requested.
  // Sample the constant body twist over one second, including the current pose.
  autoware_planning_msgs::msg::Trajectory prediction;
  prediction.header = current_odometry_ptr_->header;
  prediction.header.stamp = command.stamp;
  const auto & pose = current_odometry_ptr_->pose.pose;
  const double yaw = validOrientation(pose.orientation) ? tf2::getYaw(pose.orientation) : 0.0;
  const double v = command.longitudinal.velocity;
  const double vy = command.lateral_velocity_mps;
  const double omega = command.mode != Command::ACKERMANN
                         ? command.yaw_rate_radps
                         : v * std::tan(command.lateral.virtual_steering_angle_rad) / wheel_base_;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.1 * i;
    const double a = omega * t;
    const double arc = std::abs(a) < 1.e-8 ? v * t : 2.0 * v * std::sin(a / 2.0) / omega;
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.time_from_start = rclcpp::Duration::from_seconds(t);
    point.pose.position = pose.position;
    point.pose.position.x += arc * std::cos(yaw + a / 2.0);
    point.pose.position.y += arc * std::sin(yaw + a / 2.0);
    const double side = std::abs(a)<1.e-8 ? vy*t : 2.*vy*std::sin(a/2.)/omega;
    point.pose.position.x -= side * std::sin(yaw+a/2.);
    point.pose.position.y += side * std::cos(yaw+a/2.);
    point.pose.orientation.z = std::sin((yaw + a) / 2.0);
    point.pose.orientation.w = std::cos((yaw + a) / 2.0);
    point.longitudinal_velocity_mps = static_cast<float>(v);
    point.lateral_velocity_mps = static_cast<float>(vy);
    point.heading_rate_rps = static_cast<float>(omega);
    prediction.points.push_back(point);
  }
  terminal_prediction_pub_->publish(prediction);
  control_cmd_pub_->publish(command);
  published_time_publisher_->publish_if_subscribed(control_cmd_pub_, command.stamp);
  if (enable_control_cmd_horizon_pub_) {
    ControlHorizon horizon;
    horizon.stamp = command.stamp;
    horizon.time_step_ms = ctrl_period_ * 1000.0;
    horizon.controls.push_back(command);
    control_cmd_horizon_pub_->publish(horizon);
  }
}

void Controller::callbackTimerControl()
{
  anlorx_control_msgs::msg::AnlorxControl out;
  out.stamp = this->now();

  // 1. create input data
  const auto input_data = createInputData(*get_clock());
  if (!input_data) {
    terminal_.interrupt();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "Control is skipped since input data is not ready.");
    return;
  }

  // A stationary rotation can be more than 90 degrees off the lane tangent.
  // Handle it before lane-tracking readiness and nearest-yaw checks.
  if (applyTask(out) || applyTerminalControl(out)) {
    out.control_time = out.lateral.stamp = out.longitudinal.stamp = out.stamp;
    out.lateral.control_time = out.longitudinal.control_time = out.stamp;
    publishTerminalControl(out);
    diag_updater_->force_update();
    return;
  }

  // 2. check if controllers are ready
  const bool is_lat_ready = lateral_controller_->isReady(*input_data);
  const bool is_lon_ready = longitudinal_controller_->isReady(*input_data);
  if (!is_lat_ready || !is_lon_ready) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Control is skipped since lateral and/or longitudinal controllers are not ready to run.");
    return;
  }

  // 3. run controllers
  stop_watch_.tic("lateral");
  const auto lat_out = lateral_controller_->run(*input_data);
  publishProcessingTime(stop_watch_.toc("lateral"), pub_processing_time_lat_ms_);

  stop_watch_.tic("longitudinal");
  const auto lon_out = longitudinal_controller_->run(*input_data);
  publishProcessingTime(stop_watch_.toc("longitudinal"), pub_processing_time_lon_ms_);

  // 4. sync with each other controllers
  longitudinal_controller_->sync(lat_out.sync_data);
  lateral_controller_->sync(lon_out.sync_data);

  // TODO(Horibe): Think specification. This comes from the old implementation.
  if (isTimeOut(lon_out, lat_out)) return;

  // 4.5. update diagnostics
  diag_updater_->force_update();

  // 5. publish control command
  out.lateral = lat_out.control_cmd;
  out.longitudinal = lon_out.control_cmd;
  out.control_time = out.stamp;
  control_cmd_pub_->publish(out);

  // 6. publish debug
  published_time_publisher_->publish_if_subscribed(control_cmd_pub_, out.stamp);
  publishDebugMarker(*input_data, lat_out);

  // 7. publish experimental topic
  if (enable_control_cmd_horizon_pub_) {
    const auto control_horizon =
      mergeLatLonHorizon(lat_out.control_cmd_horizon, lon_out.control_cmd_horizon, this->now());
    if (control_horizon.has_value()) {
      control_cmd_horizon_pub_->publish(control_horizon.value());
    }
  }
}

void Controller::publishDebugMarker(
  const trajectory_follower::InputData & input_data,
  const trajectory_follower::LateralOutput & lat_out) const
{
  visualization_msgs::msg::MarkerArray debug_marker_array{};

  // steer converged marker
  {
    auto marker = autoware_utils::create_default_marker(
      "map", this->now(), "steer_converged", 0, visualization_msgs::msg::Marker::TEXT_VIEW_FACING,
      autoware_utils::create_marker_scale(0.0, 0.0, 1.0),
      autoware_utils::create_marker_color(1.0, 1.0, 1.0, 0.99));
    marker.pose = input_data.current_odometry.pose.pose;

    std::stringstream ss;
    const double current = input_data.current_steering.steering_tire_angle;
    const double cmd = lat_out.control_cmd.virtual_steering_angle_rad;
    const double diff = current - cmd;
    ss << "current:" << current << " cmd:" << cmd << " diff:" << diff
       << (lat_out.sync_data.is_steer_converged ? " (converged)" : " (not converged)");
    marker.text = ss.str();

    debug_marker_array.markers.push_back(marker);
  }

  debug_marker_pub_->publish(debug_marker_array);
}

void Controller::publishProcessingTime(
  const double t_ms, const rclcpp::Publisher<Float64Stamped>::SharedPtr pub)
{
  Float64Stamped msg{};
  msg.stamp = this->now();
  msg.data = t_ms;
  pub->publish(msg);
}

std::optional<ControlHorizon> Controller::mergeLatLonHorizon(
  const LateralHorizon & lateral_horizon, const LongitudinalHorizon & longitudinal_horizon,
  const rclcpp::Time & stamp)
{
  if (lateral_horizon.controls.empty() || longitudinal_horizon.controls.empty()) {
    return std::nullopt;
  }

  anlorx_control_msgs::msg::AnlorxControlHorizon control_horizon{};
  control_horizon.stamp = stamp;

  // If either of the horizons has only one control, repeat the control to match the other horizon.
  if (lateral_horizon.controls.size() == 1) {
    control_horizon.time_step_ms = longitudinal_horizon.time_step_ms;
    const auto lateral = lateral_horizon.controls.front();
    for (const auto & longitudinal : longitudinal_horizon.controls) {
      anlorx_control_msgs::msg::AnlorxControl control;
      control.longitudinal = longitudinal;
      control.lateral = lateral;
      control.stamp = stamp;
      control_horizon.controls.push_back(control);
    }
    return control_horizon;
  }
  if (longitudinal_horizon.controls.size() == 1) {
    control_horizon.time_step_ms = lateral_horizon.time_step_ms;
    const auto longitudinal = longitudinal_horizon.controls.front();
    for (const auto & lateral : lateral_horizon.controls) {
      anlorx_control_msgs::msg::AnlorxControl control;
      control.longitudinal = longitudinal;
      control.lateral = lateral;
      control.stamp = stamp;
      control_horizon.controls.push_back(control);
    }
    return control_horizon;
  }

  // If both horizons have multiple controls, align the time steps and zero-order hold the controls.
  // calculate greatest common divisor of time steps
  const auto gcd_double = [](const double a, const double b) {
    const double precision = 1e9;
    const auto int_a = std::llround(a * precision);
    const auto int_b = std::llround(b * precision);
    return static_cast<double>(std::gcd(int_a, int_b)) / precision;
  };
  const double time_step_ms =
    gcd_double(lateral_horizon.time_step_ms, longitudinal_horizon.time_step_ms);
  control_horizon.time_step_ms = time_step_ms;

  const auto lateral_controls = resampleHorizonByZeroOrderHold(
    lateral_horizon.controls, lateral_horizon.time_step_ms, time_step_ms);
  const auto longitudinal_controls = resampleHorizonByZeroOrderHold(
    longitudinal_horizon.controls, longitudinal_horizon.time_step_ms, time_step_ms);

  if (lateral_controls.size() != longitudinal_controls.size()) {
    return std::nullopt;
  }

  const size_t num_steps = lateral_controls.size();
  for (size_t i = 0; i < num_steps; ++i) {
    anlorx_control_msgs::msg::AnlorxControl control{};
    control.stamp = stamp;
    control.lateral = lateral_controls.at(i);
    control.longitudinal = longitudinal_controls.at(i);
    control_horizon.controls.push_back(control);
  }
  return control_horizon;
}

}  // namespace autoware::motion::control::trajectory_follower_node

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::motion::control::trajectory_follower_node::Controller)
