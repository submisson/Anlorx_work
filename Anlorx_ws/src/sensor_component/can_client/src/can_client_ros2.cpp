#include "nmodel_protocol.hpp"

#include <anlorx_control_msgs/msg/anlorx_four_wheel_command.hpp>
#include <anlorx_vehicle_msgs/msg/anlorx_four_wheel_status.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/srv/control_mode_command.hpp>
#include <can_msgs/msg/frame.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tier4_vehicle_msgs/msg/vehicle_emergency_stamped.hpp>

#include <chrono>
#include <memory>
#include <stdexcept>

namespace nmodel
{
using Can = can_msgs::msg::Frame;
using Status = anlorx_vehicle_msgs::msg::AnlorxFourWheelStatus;
using Command = anlorx_control_msgs::msg::AnlorxFourWheelCommand;
using Gear = autoware_vehicle_msgs::msg::GearReport;
using Shift = autoware_vehicle_msgs::msg::GearCommand;
using Mode = autoware_vehicle_msgs::msg::ControlModeReport;
using Request = autoware_vehicle_msgs::srv::ControlModeCommand;
using Emergency = tier4_vehicle_msgs::msg::VehicleEmergencyStamped;
using namespace std::chrono_literals;

class Client : public rclcpp::Node
{
  static constexpr int64_t ttl = 200000000;
  const double radius_;
  const bool enabled_;
  const int auth_id_;
  bool engaged_{false}, emergency_{true};
  int64_t feedback_{}, authorization_{}, command_{}, deadline_{}, last_emergency_{};
  int64_t last_gear_{}, last_tick_{}, change_{};
  uint8_t gear_{Gear::PARK}, counter_{};
  Wheels measured_{}, target_{};
  rclcpp::Publisher<Can>::SharedPtr tx_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<Mode>::SharedPtr mode_;
  rclcpp::Publisher<Gear>::SharedPtr gear_status_;
  rclcpp::Subscription<Can>::SharedPtr rx_;
  rclcpp::Subscription<Command>::SharedPtr wheels_;
  rclcpp::Subscription<Emergency>::SharedPtr estop_;
  rclcpp::Subscription<Shift>::SharedPtr shift_;
  rclcpp::Service<Request>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;

  static int64_t ns(const builtin_interfaces::msg::Time & stamp)
  {
    return int64_t(stamp.sec) * 1000000000 + stamp.nanosec;
  }
  static bool fresh(int64_t stamp, int64_t t)
  {
    return stamp > 0 && stamp <= t && t - stamp < ttl;
  }
  bool authorized(int64_t t) const
  {
    return enabled_ && fresh(authorization_, t) && fresh(feedback_, t);
  }
  bool permitted(int64_t t) const
  {
    return engaged_ && authorized(t) && !emergency_ && fresh(last_emergency_, t) &&
      fresh(last_gear_, t) && (gear_ == Gear::DRIVE || gear_ == Gear::REVERSE);
  }

  void transmit(const Bytes & data)
  {
    Can out;
    out.header.stamp = now();
    out.id = command_id;
    out.dlc = 8;
    out.data = data;
    tx_->publish(out);
    out.id = counter_id;
    out.data = counter_frame(data, counter_);
    tx_->publish(out);
  }

  void disengage()
  {
    if (engaged_) transmit(hold(measured_));
    engaged_ = false;
    deadline_ = 0;
  }

  void publish_status(int64_t stamp, bool valid)
  {
    Status out;
    out.header.stamp = rclcpp::Time(stamp);
    out.header.frame_id = "base_link";
    unsigned i = 0;
    for (auto * wheel : {&out.front_left, &out.front_right, &out.rear_left, &out.rear_right}) {
      wheel->steering_angle_rad = measured_[i].angle;
      wheel->drive_velocity_radps = measured_[i++].speed;
      // 0x224 carries no individual drive fault bits. Report sample usability only.
      wheel->steering_angle_valid = wheel->drive_velocity_valid = valid;
      wheel->healthy = wheel->ready = valid;
    }
    status_->publish(out);
  }

  void receive(const Can & frame)
  {
    if (frame.is_error || frame.is_rtr || frame.dlc != 8) return;
    const auto t = now().nanoseconds(), stamp = ns(frame.header.stamp);
    const auto & d = frame.data;
    if (!fresh(stamp, t)) return;
    if (frame.id == feedback_id && !frame.is_extended) {
      if (stamp <= feedback_) return;
      const auto decoded = decode(d, radius_);
      if (!decoded) {
        feedback_ = 0;
        disengage();
        return publish_status(stamp, false);
      }
      measured_ = *decoded;
      feedback_ = stamp;
      publish_status(stamp, true);
    } else if (auth_id_ >= 0 && frame.id == static_cast<uint32_t>(auth_id_)) {
      // Bind the legacy 01 02 03 04 signature to a site-confirmed CAN ID.
      if (d[0] == 1 && d[1] == 2 && d[2] == 3 && d[3] == 4 && d[5] == 3) {
        authorization_ = stamp;
      } else {
        authorization_ = 0;
        disengage();
      }
    }
  }

  void on_command(const Command & msg)
  {
    const auto t = now().nanoseconds(), stamp = ns(msg.header.stamp);
    deadline_ = 0;
    if (!permitted(t) || msg.header.frame_id != "base_link" || !fresh(stamp, t) ||
        stamp <= command_ || stamp <= change_ || ns(msg.control_time) > t ||
        ns(msg.valid_until) <= t || ns(msg.valid_until) > stamp + ttl) return;
    command_ = stamp;
    deadline_ = ns(msg.valid_until);
    unsigned i = 0;
    for (const auto * w : {&msg.front_left, &msg.front_right, &msg.rear_left, &msg.rear_right}) {
      target_[i++] = {w->steering_angle_rad, w->drive_velocity_radps};
    }
  }

  void tick()
  {
    const auto t = now().nanoseconds();
    if (t < last_tick_) {
      disengage();
      command_ = authorization_ = last_emergency_ = last_gear_ = 0;
      emergency_ = true;
      gear_ = Gear::PARK;
    }
    last_tick_ = t;
    if (feedback_ && !fresh(feedback_, t)) {
      publish_status(feedback_, false);
      feedback_ = 0;
    }
    if (!authorized(t)) disengage();
    if (engaged_) {
      if (!permitted(t) || t >= deadline_ || !fresh(command_, t)) deadline_ = 0;
      transmit(deadline_ ? encode(target_, measured_, radius_) : hold(measured_));
    }
    Mode mode;
    mode.stamp = rclcpp::Time(t);
    mode.mode = engaged_ ? Mode::AUTONOMOUS : Mode::MANUAL;
    mode_->publish(mode);
    // Software direction selection only. NModel encodes direction per wheel.
    Gear gear;
    gear.stamp = mode.stamp;
    gear.report = fresh(last_gear_, t) ? gear_ : Gear::PARK;
    gear_status_->publish(gear);
  }

public:
  Client()
  : Node("can_client"), radius_(declare_parameter("wheel_radius", 0.175)),
    enabled_(declare_parameter("enable_tx", false)), auth_id_(declare_parameter<int>("authorization_id", -1))
  {
    if (!std::isfinite(radius_) || radius_ <= 0) throw std::invalid_argument("invalid wheel_radius");
    if (enabled_ && (auth_id_ < 0 || auth_id_ > 0x1fffffff || auth_id_ == 0x224 ||
        auth_id_ == 0x29a || auth_id_ == 0x29c))
      throw std::invalid_argument("Confirm the NModel authorization_id before enabling TX");
    if (enabled_) tx_ = create_publisher<Can>("/can_box_cmd", 10);
    status_ = create_publisher<Status>("/vehicle/status/four_wheel_status", 5);
    mode_ = create_publisher<Mode>("/vehicle/status/control_mode", 5);
    gear_status_ = create_publisher<Gear>("/vehicle/status/gear_status", 5);
    rx_ = create_subscription<Can>("/can_box_raw", 100, [this](const Can & m) {receive(m);});
    wheels_ = create_subscription<Command>("/vehicle/command/four_wheel_cmd", 1,
      [this](const Command & m) {on_command(m);});
    estop_ = create_subscription<Emergency>("/control/command/emergency_cmd", 5,
      [this](const Emergency & m) {
        const auto t = now().nanoseconds(), stamp = ns(m.stamp);
        if (m.emergency || stamp > last_emergency_) {
          emergency_ = m.emergency || !fresh(stamp, t);
          if (stamp <= t) last_emergency_ = std::max(stamp, last_emergency_);
          if (emergency_) {
            deadline_ = 0;
            if (engaged_) transmit(hold(measured_));
          }
        }
      });
    shift_ = create_subscription<Shift>("/control/command/gear_cmd", 5,
      [this](const Shift & m) {
        const auto t = now().nanoseconds(), stamp = ns(m.stamp);
        if (!fresh(stamp, t) || stamp <= last_gear_ || m.command == Shift::NONE) return;
        if (gear_ != m.command) {
          change_ = t;
          deadline_ = 0;
          gear_ = m.command;
        }
        last_gear_ = stamp;
      });
    service_ = create_service<Request>("/control/control_mode_request",
      [this](const std::shared_ptr<Request::Request> req, std::shared_ptr<Request::Response> res) {
        const auto t = now().nanoseconds();
        res->success = false;
        if (req->mode == Request::Request::MANUAL) {
          disengage();
          res->success = true;
        } else if (req->mode == Request::Request::NO_COMMAND) {
          res->success = true;
        } else if (req->mode == Request::Request::AUTONOMOUS && authorized(t)) {
          if (!engaged_) change_ = t;
          engaged_ = true;
          res->success = true;
        }
      });
    timer_ = create_wall_timer(20ms, [this] {tick();});
  }
};
}  // namespace nmodel

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nmodel::Client>());
  rclcpp::shutdown();
  return 0;
}
