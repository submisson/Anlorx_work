#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "manager/node_manager.hpp"

namespace robosense::lidar {

class RsLidarComponent final : public rclcpp::Node {
 public:
  explicit RsLidarComponent(const rclcpp::NodeOptions& options)
      : Node("rslidar_sdk", options) {
    const auto path = declare_parameter<std::string>("config_path", "");
    if (path.empty()) throw std::invalid_argument("config_path is required for RsLidarComponent");
    const auto period = declare_parameter<int64_t>("host_frame_period_ms", -1);
    if (period < -1 || period > UINT16_MAX)
      throw std::invalid_argument("Invalid host_frame_period_ms");
    auto config = YAML::LoadFile(path);
    if (period >= 0) {
      for (auto device : config["lidar"]) {
        device["driver"]["host_frame_period_ms"] = static_cast<uint16_t>(period);
        if (period > 0) {
          device["driver"]["use_lidar_clock"] = false;
          device["ros"]["ros_realtime_point_cloud"] = true;
        }
      }
    }
    manager_.setPublisherNode(*this);
    manager_.init(config);
    manager_.start();
  }

 private:
  NodeManager manager_;
};

}  // namespace robosense::lidar

RCLCPP_COMPONENTS_REGISTER_NODE(robosense::lidar::RsLidarComponent)
