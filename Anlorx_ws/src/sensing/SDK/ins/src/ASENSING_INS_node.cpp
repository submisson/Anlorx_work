#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "ins/msg/asensing.hpp"
#include "ins/protocol.hpp"
#include "ins/serial_port.hpp"
#include <chrono>
#include <memory>
#include <string>
using namespace ins_protocol;
using namespace std::chrono_literals;
namespace {
geometry_msgs::msg::Quaternion makeQuaternion(double roll, double pitch, double yaw) {
  tf2::Quaternion q; q.setRPY(roll,pitch,yaw); q.normalize();
  geometry_msgs::msg::Quaternion m; m.x=q.x(); m.y=q.y(); m.z=q.z(); m.w=q.w(); return m;
}
  ins::msg::ASENSING buildAsensingMsg(const AsensingFrame &frame, const AsensingState &state)
  {
    ins::msg::ASENSING msg;

    msg.latitude = frame.latitude;
    msg.longitude = frame.longitude;
    msg.altitude = frame.altitude;

    msg.north_velocity = frame.north_velocity;
    msg.east_velocity = frame.east_velocity;
    msg.ground_velocity = frame.down_velocity; // Keep original driver field mapping: parsed D velocity was published here.

    msg.roll = frame.roll_deg;
    msg.pitch = frame.pitch_deg;
    msg.azimuth = frame.yaw_deg;

    msg.x_angular_velocity = frame.gyro_x_deg_s;
    msg.y_angular_velocity = frame.gyro_y_deg_s;
    msg.z_angular_velocity = frame.gyro_z_deg_s;

    msg.x_acc = frame.acc_x_g;
    msg.y_acc = frame.acc_y_g;
    msg.z_acc = frame.acc_z_g;

    msg.latitude_std = state.latitude_std;
    msg.longitude_std = state.longitude_std;
    msg.altitude_std = state.altitude_std;

    msg.north_velocity_std = state.north_velocity_std;
    msg.east_velocity_std = state.east_velocity_std;
    msg.ground_velocity_std = state.ground_velocity_std;

    msg.roll_std = state.roll_std;
    msg.pitch_std = state.pitch_std;
    msg.azimuth_std = state.azimuth_std;

    msg.ins_status = frame.ins_status;
    msg.position_type = state.position_type;
    msg.sec_of_week = state.sec_of_week;
    msg.gps_week_number = state.gps_week_number;
    msg.temperature = state.temperature;
    msg.wheel_speed_status = state.wheel_speed_status;
    msg.heading_type = state.heading_type;
    msg.numsv = state.numsv;

    return msg;
  }

  sensor_msgs::msg::Imu buildGpsImuCompatibleImuMsg(const AsensingFrame &frame,
                                               const AsensingState &state,
                                               const rclcpp::Time &stamp,
                                               const std::string &frame_id,
                                               bool vehicle_frame_output,
                                               bool gps_imu_axis_compatible,
                                               bool gps_imu_covariance_compatible,
                                               bool orientation_enu)
  {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;

    const double acc_x_m_s2 = frame.acc_x_g * STANDARD_GRAVITY;
    const double acc_y_m_s2 = frame.acc_y_g * STANDARD_GRAVITY;
    const double acc_z_m_s2 = frame.acc_z_g * STANDARD_GRAVITY;

    if (vehicle_frame_output)
    {
      // Vehicle/LiDAR frame used by LIO-SAM (ROS REP-105):
      //   x: forward, y: left, z: up.
      // The ASENSING unit in this vehicle is mounted with:
      //   raw x: vehicle forward, raw y: vehicle right, raw z: down.
      // Therefore vectors must be rotated by Rx(pi): [x, y, z] -> [x, -y, -z].
      msg.linear_acceleration.x = acc_x_m_s2;
      msg.linear_acceleration.y = -acc_y_m_s2;
      msg.linear_acceleration.z = -acc_z_m_s2;

      msg.angular_velocity.x = frame.gyro_x_deg_s * DEG_TO_RAD;
      msg.angular_velocity.y = -frame.gyro_y_deg_s * DEG_TO_RAD;
      msg.angular_velocity.z = -frame.gyro_z_deg_s * DEG_TO_RAD;

      // Keep original Euler sign convention; optional ENU yaw offset assumes NED heading.
      const double roll_rad = frame.roll_deg * DEG_TO_RAD;
      const double pitch_rad = -frame.pitch_deg * DEG_TO_RAD;
      const double yaw_rad = -frame.yaw_deg * DEG_TO_RAD + (orientation_enu ? 90.0 * DEG_TO_RAD : 0.0);
      msg.orientation = makeQuaternion(roll_rad, pitch_rad, yaw_rad);
    }
    else
    {
      double roll_rad = frame.roll_deg * DEG_TO_RAD;
      double pitch_rad = frame.pitch_deg * DEG_TO_RAD;
      double yaw_rad = frame.yaw_deg * DEG_TO_RAD;

      if (gps_imu_axis_compatible)
      {
        // Legacy gps_imu-compatible output kept for older downstream packages.
        roll_rad = -frame.roll_deg * DEG_TO_RAD;
        pitch_rad = frame.pitch_deg * DEG_TO_RAD;
        yaw_rad = frame.yaw_deg * DEG_TO_RAD;
      }

      msg.orientation = makeQuaternion(roll_rad, pitch_rad, yaw_rad);
      msg.angular_velocity.x = frame.gyro_x_deg_s * DEG_TO_RAD;
      msg.angular_velocity.y = frame.gyro_y_deg_s * DEG_TO_RAD;
      msg.angular_velocity.z = frame.gyro_z_deg_s * DEG_TO_RAD;

      if (gps_imu_axis_compatible)
      {
        // Legacy gps_imu-compatible acceleration convention.
        msg.linear_acceleration.x = acc_y_m_s2;
        msg.linear_acceleration.y = -acc_x_m_s2;
        msg.linear_acceleration.z = acc_z_m_s2;
      }
      else
      {
        msg.linear_acceleration.x = acc_x_m_s2;
        msg.linear_acceleration.y = acc_y_m_s2;
        msg.linear_acceleration.z = acc_z_m_s2;
      }
    }

    msg.orientation_covariance.fill(0.0);
    msg.angular_velocity_covariance.fill(0.0);
    msg.linear_acceleration_covariance.fill(0.0);

    if (gps_imu_covariance_compatible && !vehicle_frame_output)
    {
      // Match the non-standard gps_imu convention: extra raw fields are placed in orientation_covariance.
      msg.orientation_covariance[0] = frame.roll_deg;
      msg.orientation_covariance[1] = frame.pitch_deg;
      msg.orientation_covariance[2] = frame.yaw_deg;
      msg.orientation_covariance[3] = frame.east_velocity;  // Ve
      msg.orientation_covariance[4] = frame.north_velocity; // Vn
      msg.orientation_covariance[5] = frame.ground_speed;   // gps_imu used vehicle_speed here; ASENSING computes it from Vn/Ve.
    }
    else
    {
      if (validStd(state.roll_std) && validStd(state.pitch_std) && validStd(state.azimuth_std))
      {
        msg.orientation_covariance[0] = std::pow(state.roll_std * DEG_TO_RAD, 2);
        msg.orientation_covariance[4] = std::pow(state.pitch_std * DEG_TO_RAD, 2);
        msg.orientation_covariance[8] = std::pow(state.azimuth_std * DEG_TO_RAD, 2);
      }
      else
      {
        // Estimate exists but its covariance is unknown: keep all zeros.
      }

      // ASENSING V1.02 does not provide angular-rate or acceleration covariance in this packet.
      // Measurements exist; all-zero covariance indicates unknown uncertainty.
    }

    return msg;
  }

  sensor_msgs::msg::NavSatFix buildGpsImuCompatibleFixMsg(const AsensingFrame &frame,
                                                     const AsensingState &state,
                                                     const rclcpp::Time &stamp,
                                                     const std::string &frame_id,
                                                     bool legacy_gps_status)
  {
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;

    // Original legacy encoding is optional: standard ROS status/service by default.
    if (legacy_gps_status) {
      msg.status.status = state.position_type == 0 ? sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX
        : static_cast<int8_t>(state.position_type - 1);
      msg.status.service = static_cast<uint16_t>(state.numsv);
    } else {
      msg.status.status = state.position_type == 0 ? sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX
        : sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      // No constellation bitmask in the original decoded fields; do not invent one.
      msg.status.service = 0;
    }

    msg.latitude = frame.latitude;
    msg.longitude = frame.longitude;
    msg.altitude = frame.altitude;

    msg.position_covariance.fill(0.0);
    if (validStd(state.latitude_std) && validStd(state.longitude_std) && validStd(state.altitude_std))
    {
      const double east_std = legacy_gps_status ? state.latitude_std : state.longitude_std;
      const double north_std = legacy_gps_status ? state.longitude_std : state.latitude_std;
      msg.position_covariance[0] = east_std * east_std;
      msg.position_covariance[4] = north_std * north_std;
      msg.position_covariance[8] = static_cast<double>(state.altitude_std) * state.altitude_std;
      msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    }
    else
    {
      // Fallback used by gps_imu when ASENSING has not yet sent pdata_type=0.
      if (legacy_gps_status) {
        msg.position_covariance[0] = 0.01;
        msg.position_covariance[4] = 0.01;
        msg.position_covariance[8] = 0.01;
      }
      msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    }

    return msg;
  }

} // namespace

class InsNode : public rclcpp::Node {
  using Steady = std::chrono::steady_clock;
public:
  InsNode() : Node("ins") {
    port_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baudrate_ = declare_parameter<int>("baudrate",230400);
    (void)ins_io::baudConstant(baudrate_);
    frame_id_ = declare_parameter<std::string>("frame_id","base_link");
    gps_frame_id_ = declare_parameter<std::string>("gps_frame_id","");
    if (gps_frame_id_.empty()) gps_frame_id_ = frame_id_;
    auto imu_topic = declare_parameter<std::string>("imu_topic","/imu_raw");
    auto gps_topic = declare_parameter<std::string>("gps_topic","/gps/fix");
    auto raw_topic = declare_parameter<std::string>("asensing_topic","ASENSING_INS");
    if (!raw_topic.empty() && raw_topic.front()!='/') raw_topic = "/INS/"+raw_topic;
    bool raw = declare_parameter<bool>("publish_asensing_msg",true);
    vehicle_ = declare_parameter<bool>("vehicle_frame_output",true);
    legacy_axis_ = declare_parameter<bool>("gps_imu_axis_compatible",false);
    legacy_cov_ = declare_parameter<bool>("gps_imu_covariance_compatible",false);
    legacy_gps_ = declare_parameter<bool>("legacy_gps_status",false);
    orientation_enu_ = declare_parameter<bool>("orientation_enu",false);
    use_gps_time_ = declare_parameter<bool>("use_gps_time",false);
    leap_ = declare_parameter<int>("gps_utc_leap_seconds",18);
    auto mode = declare_parameter<std::string>("frame_mode","auto");
    parser_ = Parser(frameMode(mode));
    int depth = declare_parameter<int>("qos_depth",100);
    bool reliable = declare_parameter<bool>("qos_reliable",true);
    int poll_ms = declare_parameter<int>("poll_interval_ms",1);
    int idle_ms = declare_parameter<int>("auto_idle_ms",20);
    int reconnect_ms = declare_parameter<int>("reconnect_ms",1000);
    if (depth<1 || poll_ms<1 || idle_ms<1 || reconnect_ms<1 || leap_<0 || leap_>100)
      throw std::invalid_argument("invalid QoS, timing or leap-second parameter");
    idle_ = std::chrono::milliseconds(idle_ms);
    reconnect_ = std::chrono::milliseconds(reconnect_ms);
    rclcpp::QoS qos{rclcpp::KeepLast(static_cast<size_t>(depth))};
    if (reliable) qos.reliable(); else qos.best_effort();
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic,qos);
    gps_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(gps_topic,qos);
    if (raw) raw_pub_ = create_publisher<ins::msg::ASENSING>(raw_topic,qos);
    timer_ = create_wall_timer(std::chrono::milliseconds(poll_ms),[this]{tick();});
    stats_timer_ = create_wall_timer(5s,[this]{stats();});
    RCLCPP_INFO(get_logger(),"ASENSING: %s @ %d, frame_mode=%s, frame_id=%s, QoS=%s, GPS time=%s",
        port_.c_str(),baudrate_,mode.c_str(),frame_id_.c_str(),reliable?"reliable":"best_effort",use_gps_time_?"on":"off");
    if (!vehicle_) RCLCPP_WARN(get_logger(),"Legacy/raw axes enabled; verify mounting before using LIO-SAM");
    if (orientation_enu_ && !vehicle_) RCLCPP_WARN(get_logger(),"orientation_enu only applies to vehicle_frame_output=true");
  }
private:
  rclcpp::Time stamp() {
    auto host = now();
    if (!use_gps_time_ || get_clock()->ros_time_is_active()) return host;
    const auto &s = parser_.state;
    if (!std::isfinite(s.gps_week_number) || s.gps_week_number<=0 ||
        !std::isfinite(s.sec_of_week) || s.sec_of_week<0 || s.sec_of_week>=SECONDS_PER_GPS_WEEK)
      return host;
    const double unix_s=GPS_UNIX_EPOCH_OFFSET+s.gps_week_number*SECONDS_PER_GPS_WEEK+s.sec_of_week-leap_;
    // builtin_interfaces/Time.sec is int32. Reject corrupt or out-of-range weeks.
    if (!std::isfinite(unix_s) || unix_s<=0 || unix_s>=2147483648.0) return host;
    return rclcpp::Time(static_cast<int64_t>(std::llround(unix_s*1e9)),host.get_clock_type());
  }
  void tick() {
    auto t=Steady::now();
    if (!serial_.isOpen()) {
      if (t<next_open_) return;
      next_open_=t+reconnect_;
      try {
        serial_.open(port_,baudrate_); parser_.reset(); last_rx_=t;
        RCLCPP_INFO(get_logger(),"Serial opened: %s",port_.c_str());
      } catch (const std::exception &e) {
        RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,"Cannot open %s: %s",port_.c_str(),e.what()); return;
      }
    }
    try {
      // Drain up to 64 KiB per tick so a noisy port cannot starve the executor.
      for (int i=0;i<16;++i) {
        auto bytes=serial_.readAvailable();
        if (bytes.empty()) break;
        rx_bytes_+=bytes.size(); last_rx_=Steady::now(); parser_.append(bytes);
        publishFrames(false);
      }
      if (Steady::now()-last_rx_>=idle_) publishFrames(true);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(),"Serial/processing error: %s; reconnecting",e.what());
      serial_.close(); parser_.reset(); next_open_=Steady::now()+reconnect_;
    }
  }
  void publishFrames(bool idle) {
    AsensingFrame f;
    while (parser_.next(f,idle)) {
      auto ts=stamp();
      if (raw_pub_) raw_pub_->publish(buildAsensingMsg(f,parser_.state));
      imu_pub_->publish(buildGpsImuCompatibleImuMsg(f,parser_.state,ts,frame_id_,vehicle_,legacy_axis_,legacy_cov_,orientation_enu_));
      gps_pub_->publish(buildGpsImuCompatibleFixMsg(f,parser_.state,ts,gps_frame_id_,legacy_gps_));
    }
  }
  void stats() {
    auto t=Steady::now();
    const double seconds=std::chrono::duration<double>(t-stats_at_).count();
    RCLCPP_INFO(get_logger(),"serial=%s RX=%.0f B/s valid=%.2f Hz total=%llu checksum_errors=%llu discarded=%llu",
      serial_.isOpen()?"open":"closed",(rx_bytes_-last_bytes_)/seconds,(parser_.frames-last_frames_)/seconds,
      static_cast<unsigned long long>(parser_.frames),static_cast<unsigned long long>(parser_.checksum_errors),
      static_cast<unsigned long long>(parser_.discarded_bytes));
    stats_at_=t; last_bytes_=rx_bytes_; last_frames_=parser_.frames;
  }
  std::string port_,frame_id_,gps_frame_id_;
  int baudrate_=230400,leap_=18;
  bool vehicle_=true,legacy_axis_=false,legacy_cov_=false,legacy_gps_=false,orientation_enu_=false,use_gps_time_=false;
  ins_io::SerialPort serial_;
  Parser parser_;
  Steady::time_point next_open_{},last_rx_{},stats_at_=Steady::now();
  std::chrono::milliseconds idle_{20},reconnect_{1000};
  uint64_t rx_bytes_=0,last_bytes_=0,last_frames_=0;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Publisher<ins::msg::ASENSING>::SharedPtr raw_pub_;
  rclcpp::TimerBase::SharedPtr timer_,stats_timer_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try { rclcpp::spin(std::make_shared<InsNode>()); }
  catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("ins"),"%s",e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
