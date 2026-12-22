#include "kinematics.hpp"

#include <anlorx_control_msgs/msg/anlorx_control.hpp>
#include <anlorx_control_msgs/msg/anlorx_four_wheel_command.hpp>
#include <anlorx_vehicle_msgs/msg/anlorx_four_wheel_status.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tier4_vehicle_msgs/msg/vehicle_emergency_stamped.hpp>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <vector>

namespace four_ws
{
using Control = anlorx_control_msgs::msg::AnlorxControl;
using Command = anlorx_control_msgs::msg::AnlorxFourWheelCommand;
using Status = anlorx_vehicle_msgs::msg::AnlorxFourWheelStatus;
using Mode = autoware_vehicle_msgs::msg::ControlModeReport;
using Gear = autoware_vehicle_msgs::msg::GearReport;
using Steering = autoware_vehicle_msgs::msg::SteeringReport;
using Velocity = autoware_vehicle_msgs::msg::VelocityReport;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
using Emergency = tier4_vehicle_msgs::msg::VehicleEmergencyStamped;
using namespace std::chrono_literals;

class Adapter : public rclcpp::Node
{
  static constexpr int64_t ttl = 200000000;
  Geometry geometry_;
  Wheels measured_{};
  State state_{};
  bool emergency_{true}, active_{false}, rotating_{false}, crabbing_{false};
  uint8_t mode_{Mode::MANUAL}, gear_{Gear::PARK};
  int64_t last_now_{}, feedback_{}, latest_{}, mode_time_{}, gear_time_{}, emergency_time_{};
  int64_t control_{}, deadline_{};
  Control previous_;
  rclcpp::Publisher<Velocity>::SharedPtr velocity_;
  rclcpp::Publisher<Steering>::SharedPtr steering_;
  rclcpp::Publisher<Twist>::SharedPtr twist_;
  rclcpp::Publisher<Command>::SharedPtr command_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr watchdog_;

  static int64_t ns(const builtin_interfaces::msg::Time & t)
  {
    return int64_t(t.sec) * 1000000000 + t.nanosec;
  }

  int64_t clock_ns()
  {
    const auto t = now().nanoseconds();
    if (t < last_now_) {
      feedback_ = latest_ = mode_time_ = gear_time_ = emergency_time_ = control_ = 0;
      emergency_ = true;
      rotating_ = crabbing_ = false;
      stop(t);
    }
    last_now_ = t;
    return t;
  }

  static bool fresh(int64_t t, int64_t stamp)
  {
    return stamp > 0 && stamp <= t && t - stamp < ttl;
  }

  bool permitted(int64_t t) const
  {
    return !emergency_ && mode_ == Mode::AUTONOMOUS &&
      (gear_ == Gear::DRIVE || gear_ == Gear::REVERSE) &&
      fresh(t, control_) && fresh(t, feedback_) && fresh(t, mode_time_) &&
      fresh(t, gear_time_) && fresh(t, emergency_time_);
  }

  void send(int64_t t, const Wheels & targets, int64_t deadline)
  {
    Command out;
    out.header.frame_id = "base_link";
    out.header.stamp = rclcpp::Time(t);
    out.control_time = out.header.stamp;
    out.valid_until = rclcpp::Time(deadline);
    unsigned i = 0;
    for (auto * w : {&out.front_left, &out.front_right, &out.rear_left, &out.rear_right}) {
      w->steering_angle_rad = targets[i].angle;
      w->drive_velocity_radps = targets[i++].speed;
    }
    command_->publish(out);
    deadline_ = deadline;
  }

  void stop(int64_t t)
  {
    active_ = false;
    if (!command_ || t <= 0) return;
    auto stopped = measured_;
    for (auto & w : stopped) w.speed = 0;
    send(t, stopped, t + ttl);
  }

  void feedback(const Status & msg)
  {
    const auto t = clock_ns(), stamp = ns(msg.header.stamp);
    const bool valid = msg.header.frame_id == "base_link" && fresh(t, stamp) && stamp > latest_;
    if (valid) latest_ = stamp;
    Wheels wheels{};
    unsigned i = 0;
    bool ready = valid;
    for (const auto * w : {&msg.front_left, &msg.front_right, &msg.rear_left, &msg.rear_right}) {
      ready &= w->steering_angle_valid && w->drive_velocity_valid &&
        w->healthy && w->ready && w->fault_code == 0;
      wheels[i++] = {w->steering_angle_rad, w->drive_velocity_radps};
    }
    const auto state = ready ? geometry_.feedback(wheels) : std::nullopt;
    if (!state) {
      feedback_ = 0;
      stop(t);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Invalid or stale wheel feedback");
      return;
    }
    state_ = *state;
    measured_ = wheels;
    feedback_ = stamp;
    if (rotating_ && !can_rotate()) stop(t);
    Velocity velocity;
    velocity.header = msg.header;
    velocity.longitudinal_velocity = state_.vx;
    velocity.lateral_velocity = state_.vy;
    velocity.heading_rate = state_.yaw;
    velocity_->publish(velocity);
    Steering steering;
    steering.stamp = msg.header.stamp;
    steering.steering_tire_angle = state_.steering;
    steering_->publish(steering);
    Twist twist;
    twist.header = msg.header;
    twist.twist.twist.linear.x = state_.vx;
    twist.twist.twist.linear.y = state_.vy;
    twist.twist.twist.angular.z = state_.yaw;
    for (unsigned j = 0; j < 6; ++j) {
      twist.twist.covariance[j * 7] = (j < 2 || j == 5) ? 0.01 : 1.e6;
    }
    twist_->publish(twist);
  }

  bool can_rotate() const
  {
    return std::hypot(state_.vx, state_.vy) <= 0.01 && std::abs(state_.yaw) <= 0.4;
  }

  void control(const Control & msg)
  {
    const auto t = clock_ns(), stamp = ns(msg.stamp);
    if (stamp == control_ && msg == previous_) return;
    if (stamp <= control_ || !fresh(t, stamp)) return stop(t);
    control_ = stamp;
    previous_ = msg;
    const bool rotate = msg.mode == Control::ROTATE, crab = msg.mode == Control::CRAB;
    const auto vx = msg.longitudinal.velocity;
    if (!permitted(t) || (!rotate && !crab && msg.mode != Control::ACKERMANN) ||
        ((rotate || crab) && gear_ != Gear::DRIVE) || (rotate && !can_rotate()) ||
        (rotate != rotating_ && std::abs(state_.yaw) > 0.01) ||
        (crab != crabbing_ && (std::hypot(state_.vx, state_.vy) > 0.01 ||
          std::abs(state_.yaw) > 0.01)) ||
        (!crab && gear_ == Gear::DRIVE && vx < 0) || (gear_ == Gear::REVERSE && vx > 0)) {
      return stop(t);
    }
    const auto targets = geometry_.targets(vx, msg.lateral.virtual_steering_angle_rad,
      rotate, msg.yaw_rate_radps, crab, msg.lateral_velocity_mps, measured_);
    if (!targets) return stop(t);
    rotating_ = rotate;
    crabbing_ = crab;
    active_ = true;
    send(t, *targets, std::min({stamp, feedback_, mode_time_, gear_time_, emergency_time_}) + ttl);
  }

public:
  Adapter()
  : Node("four_wheel_adapter"),
    geometry_{declare_parameter("wheel_base", 1.2165), declare_parameter("wheel_tread", 0.68),
      declare_parameter("wheel_radius", 0.175), declare_parameter("max_steer_angle", 0.7),
      declare_parameter("max_wheel_radps", 8.571428)}
  {
    if (!geometry_.valid()) throw std::invalid_argument("invalid wheel geometry");
    velocity_ = create_publisher<Velocity>("/vehicle/status/velocity_status", 5);
    steering_ = create_publisher<Steering>("/vehicle/status/steering_status", 5);
    twist_ = create_publisher<Twist>("/vehicle/status/wheel_twist", 5);
    subscriptions_.push_back(create_subscription<Status>("/vehicle/status/four_wheel_status", 5,
      [this](const Status & m) {feedback(m);}));
    if (!declare_parameter("stock_control", true)) return;
    command_ = create_publisher<Command>("/vehicle/command/four_wheel_cmd", 1);
    subscriptions_.push_back(create_subscription<Control>("/control/command/control_cmd", 1,
      [this](const Control & m) {control(m);}));
    subscriptions_.push_back(create_subscription<Emergency>("/control/command/emergency_cmd", 5,
      [this](const Emergency & m) {
        const auto t = clock_ns(), stamp = ns(m.stamp);
        if (m.emergency || stamp > emergency_time_) {
          emergency_ = m.emergency || !fresh(t, stamp);
          if (stamp <= t) emergency_time_ = std::max(stamp, emergency_time_);
        }
        if (emergency_) stop(t);
      }));
    subscriptions_.push_back(create_subscription<Mode>("/vehicle/status/control_mode", 5,
      [this](const Mode & m) {
        const auto t = clock_ns();
        mode_time_ = ns(m.stamp);
        mode_ = m.mode;
        if (mode_ != Mode::AUTONOMOUS || !fresh(t, mode_time_)) stop(t);
      }));
    subscriptions_.push_back(create_subscription<Gear>("/vehicle/status/gear_status", 5,
      [this](const Gear & m) {
        const auto t = clock_ns();
        gear_time_ = ns(m.stamp);
        if (gear_ != m.report || !fresh(t, gear_time_)) stop(t);
        gear_ = m.report;
      }));
    watchdog_ = create_wall_timer(10ms, [this] {
      const auto t = clock_ns();
      if (active_ && (!permitted(t) || t >= deadline_)) stop(t);
    });
  }
};
}  // namespace four_ws

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<four_ws::Adapter>());
  rclcpp::shutdown();
  return 0;
}
