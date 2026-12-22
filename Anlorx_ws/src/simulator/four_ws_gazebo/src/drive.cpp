#include "command.hpp"
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo_ros/node.hpp>
#include <anlorx_control_msgs/msg/anlorx_four_wheel_command.hpp>
#include <anlorx_vehicle_msgs/msg/anlorx_four_wheel_status.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <array>
#include <cmath>
#include <cinttypes>
#include <functional>
#include <mutex>
#include <string>

namespace four_ws {
using Command = anlorx_control_msgs::msg::AnlorxFourWheelCommand;
using Status = anlorx_vehicle_msgs::msg::AnlorxFourWheelStatus;
using Joints = sensor_msgs::msg::JointState;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
using InitialPose = geometry_msgs::msg::PoseWithCovarianceStamped;

static Nanoseconds ns(const builtin_interfaces::msg::Time & t) {
  return static_cast<Nanoseconds>(t.sec) * 1000000000 + t.nanosec;
}
class FourWheelDrive final : public gazebo::ModelPlugin {
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node_ = gazebo_ros::Node::Get(sdf);
    model_ = model;
    sync_initialpose_to_gazebo_ =
      sdf->HasElement("sync_initialpose_to_gazebo") &&
      sdf->Get<bool>("sync_initialpose_to_gazebo");
    base_ = model->GetLink("base_link");
    if (!base_) { RCLCPP_ERROR(node_->get_logger(), "Missing base_link"); return; }
    const std::array<std::string, 4> corners{"FL", "FR", "RL", "RR"};
    for (std::size_t i=0; i<corners.size(); ++i) {
      steer_[i] = model->GetJoint("steer_" + corners[i] + "_joint");
      drive_[i] = model->GetJoint("wheel_" + corners[i] + "_joint");
      if (!steer_[i] || !drive_[i]) {
        RCLCPP_ERROR(node_->get_logger(), "Missing joints for %s", corners[i].c_str());
        return;
      }
      joint_msg_.name.push_back(steer_[i]->GetName());
      joint_msg_.name.push_back(drive_[i]->GetName());
    }
    joint_msg_.position.resize(8);
    joint_msg_.velocity.resize(8);
    status_ = node_->create_publisher<Status>("/vehicle/status/four_wheel_status", 5);
    states_ = node_->create_publisher<Joints>("/joint_states", 5);
    twist_ = node_->create_publisher<Twist>("/sensing/vehicle_velocity_converter/twist_with_covariance", 5);
    sub_ = node_->create_subscription<Command>("/vehicle/command/four_wheel_cmd", rclcpp::QoS(1),
      [this](Command::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        inbox_ = msg;
      });

    // Optional simulation-only behavior: treat RViz 2D Pose Estimate as a
    // teleport request. Normal Autoware localization does NOT move the simulator.
    if (sync_initialpose_to_gazebo_) {
      initial_pose_sub_ = node_->create_subscription<InitialPose>(
        "/initialpose_raw", rclcpp::QoS(10),
        [this](InitialPose::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          initial_pose_inbox_ = msg;
        });
      RCLCPP_WARN(node_->get_logger(),
        "RViz initial-pose-to-Gazebo synchronization is ENABLED. "
        "A 2D Pose Estimate will teleport the simulated four_ws model in map/world coordinates.");
    }

    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&FourWheelDrive::update, this, std::placeholders::_1));
  }

  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_);
    inbox_.reset();
    initial_pose_inbox_.reset();
    window_ = CommandWindow{};
    last_ = published_ = 0;
  }

private:
  bool applyInitialPose(const InitialPose & msg) {
    if (!model_ || (msg.header.frame_id != "map" && msg.header.frame_id != "/map")) {
      RCLCPP_WARN(node_->get_logger(),
        "Ignoring /initialpose for Gazebo teleport: frame_id must be 'map' (got '%s').",
        msg.header.frame_id.c_str());
      return false;
    }

    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const double q_norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(q_norm) ||
        q_norm < 1e-9) {
      RCLCPP_WARN(node_->get_logger(), "Ignoring invalid /initialpose (non-finite position or quaternion).");
      return false;
    }

    const double qx = q.x / q_norm;
    const double qy = q.y / q_norm;
    const double qz = q.z / q_norm;
    const double qw = q.w / q_norm;
    const double yaw = std::atan2(2.0 * (qw*qz + qx*qy),
                                  1.0 - 2.0 * (qy*qy + qz*qz));

    const auto current = model_->WorldPose();
    const ignition::math::Pose3d target(
      p.x, p.y, current.Pos().Z(),
      current.Rot().Roll(), current.Rot().Pitch(), yaw);

    model_->SetWorldPose(target);
    model_->SetLinearVel(ignition::math::Vector3d(0.0, 0.0, 0.0));
    model_->SetAngularVel(ignition::math::Vector3d(0.0, 0.0, 0.0));

    RCLCPP_WARN(node_->get_logger(),
      "Applied RViz initial pose to Gazebo model: x=%.3f y=%.3f yaw=%.3f rad "
      "(kept z=%.3f m). This is a simulation teleport, not standard localization behavior.",
      p.x, p.y, yaw, current.Pos().Z());
    return true;
  }

  void update(const gazebo::common::UpdateInfo & info) {
    const Nanoseconds now = static_cast<Nanoseconds>(info.simTime.sec)*1000000000 + info.simTime.nsec;
    if (now < last_) Reset();
    last_ = now;
    Command::ConstSharedPtr cmd;
    InitialPose::ConstSharedPtr initial_pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cmd.swap(inbox_);
      initial_pose.swap(initial_pose_inbox_);
    }

    // Apply the requested pose on the Gazebo update thread (not the ROS callback
    // thread). Keep current Z/roll/pitch because RViz's 2D Pose Estimate normally
    // has z=0 and the simulated base_link is above the ground.
    if (initial_pose && applyInitialPose(*initial_pose)) {
      window_.stop();
      cmd.reset();  // do not execute a stale wheel command on the teleport tick
    }

    // Refuse concurrent command sources rather than arbitrating their stamps.
    if (cmd || now - published_ >= 20*ms) {
      multiple_sources_ = sub_->get_publisher_count() > 1;
    }
    if (multiple_sources_) {
      window_.stop();
      cmd.reset();
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
        "Stopping: multiple publishers on /vehicle/command/four_wheel_cmd; run exactly one interface/demo.");
    }
    if (cmd) {
      Target t{ns(cmd->header.stamp), ns(cmd->control_time), ns(cmd->valid_until), {}};
      const std::array<const anlorx_control_msgs::msg::AnlorxWheelCommand *, 4> fields{
        &cmd->front_left, &cmd->front_right, &cmd->rear_left, &cmd->rear_right};
      for (std::size_t i=0; i<4; ++i) {
        t.wheels[i] = {fields[i]->steering_angle_rad, fields[i]->drive_velocity_radps};
      }
      if (cmd->header.frame_id != "base_link" || !window_.accept(t, now)) {
        window_.stop();
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
          "Stopping: rejected wheel command: %s; stamp_ns=%" PRId64 " last_stamp_ns=%" PRId64 " sim=%.6f valid_until=%.6f frame=%s",
          cmd->header.frame_id != "base_link" ? "wrong frame" : window_.rejection_reason(),
          t.stamp, window_.last_stamp(), now / 1e9, t.end / 1e9, cmd->header.frame_id.c_str());
      }
    }
    Status feedback;
    const std::array<anlorx_vehicle_msgs::msg::AnlorxWheelStatus *, 4> fields{
      &feedback.front_left, &feedback.front_right, &feedback.rear_left, &feedback.rear_right};
    const bool publish = now - published_ >= 20*ms;
    std::array<double, 4> angles, speeds;
    bool finite = true;
    for (std::size_t i=0; i<4; ++i) {
      angles[i] = steer_[i]->Position(0);
      speeds[i] = drive_[i]->GetVelocity(0);
      finite = finite && std::isfinite(angles[i]) && std::isfinite(speeds[i]);
    }
    if (!finite) window_.stop();
    const auto target = window_.at(now);
    for (std::size_t i=0; i<4; ++i) {
      const bool move = finite && target;
      const double turn_rate = move ? std::clamp(8.0*(target->wheels[i].angle-angles[i]), -1., 1.) : 0.;
      steer_[i]->SetParam("fmax", 0, 110.0);
      steer_[i]->SetParam("vel", 0, turn_rate);
      drive_[i]->SetParam("fmax", 0, 65.0);
      drive_[i]->SetParam("vel", 0, move ? target->wheels[i].speed : 0.0);
      if (publish) {
        auto & s = *fields[i];
        s.steering_angle_rad = angles[i];
        s.drive_velocity_radps = speeds[i];
        s.steering_angle_valid = std::isfinite(angles[i]);
        s.drive_velocity_valid = std::isfinite(speeds[i]);
        s.healthy = s.steering_angle_valid && s.drive_velocity_valid;
        s.ready = s.healthy;
        s.fault_code = s.healthy ? 0u : 1u;
        joint_msg_.position[2*i] = angles[i];
        joint_msg_.position[2*i+1] = drive_[i]->Position(0);
        joint_msg_.velocity[2*i] = steer_[i]->GetVelocity(0);
        joint_msg_.velocity[2*i+1] = speeds[i];
      }
    }
    if (!publish) return;
    published_ = now;
    feedback.header.stamp.sec = info.simTime.sec;
    feedback.header.stamp.nanosec = info.simTime.nsec;
    feedback.header.frame_id = "base_link";
    joint_msg_.header = feedback.header;
    status_->publish(feedback);
    states_->publish(joint_msg_);
    Twist twist;
    twist.header = feedback.header;
    const auto rot = base_->WorldPose().Rot();
    const auto v = rot.RotateVectorReverse(base_->WorldLinearVel());
    const auto w = rot.RotateVectorReverse(base_->WorldAngularVel());
    twist.twist.twist.linear.x=v.X(); twist.twist.twist.linear.y=v.Y(); twist.twist.twist.linear.z=v.Z();
    twist.twist.twist.angular.x=w.X(); twist.twist.twist.angular.y=w.Y(); twist.twist.twist.angular.z=w.Z();
    for (std::size_t i=0; i<6; ++i) twist.twist.covariance[7*i] = 0.0001;
    twist_->publish(twist);
  }
  gazebo_ros::Node::SharedPtr node_;
  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr base_;
  bool sync_initialpose_to_gazebo_{false};
  bool multiple_sources_{false};
  std::array<gazebo::physics::JointPtr, 4> steer_, drive_;
  CommandWindow window_;
  Nanoseconds last_{}, published_{};
  std::mutex mutex_;
  Command::ConstSharedPtr inbox_;
  InitialPose::ConstSharedPtr initial_pose_inbox_;
  Joints joint_msg_;
  rclcpp::Subscription<Command>::SharedPtr sub_;
  rclcpp::Subscription<InitialPose>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<Joints>::SharedPtr states_;
  rclcpp::Publisher<Twist>::SharedPtr twist_;
  gazebo::event::ConnectionPtr update_;
};
GZ_REGISTER_MODEL_PLUGIN(FourWheelDrive)
}  // namespace four_ws
