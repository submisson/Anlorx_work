#include "window_audit.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>

using mid360::WindowAudit;
using Cloud=sensor_msgs::msg::PointCloud2;
using namespace std::chrono_literals;

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("check_4ws_lidar");
  const auto seconds=node->declare_parameter<int64_t>("duration_sec",60);
  if (seconds<1 || seconds>3600) {
    RCLCPP_ERROR(node->get_logger(),"duration_sec must be in [1,3600]");
    rclcpp::shutdown();
    return 2;
  }
  std::array<std::string,6> topics;
  for (unsigned i=0; i<5; ++i)
    topics[i]="/sensing/lidar/l"+std::to_string(i+1)+"/pointcloud_before_sync";
  topics[5]="/sensing/lidar/concatenated/pointcloud";
  constexpr auto period=WindowAudit::period;
  const auto count=static_cast<unsigned>(seconds*10);
  const auto first=(node->now().nanoseconds()/period+31)*period;
  WindowAudit audit(first,count);
  std::vector<rclcpp::Subscription<Cloud>::SharedPtr> subs;
  auto qos=rclcpp::SensorDataQoS();
  qos.keep_last(1);
  for (unsigned i=0; i<topics.size(); ++i) {
    subs.push_back(node->create_subscription<Cloud>(topics[i],qos,[&,i](Cloud::ConstSharedPtr msg) {
      const auto rx=std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      const auto& t=msg->header.stamp;
      audit.observe(i,int64_t(t.sec)*1000000000LL+t.nanosec,node->now().nanoseconds(),
                    rx,!msg->width || !msg->height || msg->data.empty());
    }));
  }
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::cout<<"Checking "<<count<<" windows per topic after 3 s discovery"<<std::endl;
  // Keep observing after the last normal arrival to count late deliveries.
  const auto finish=first+int64_t(count)*period+1000000000LL;
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(seconds+6);
  while (rclcpp::ok() && node->now().nanoseconds()<finish &&
         std::chrono::steady_clock::now()<deadline) exec.spin_once(50ms);
  std::cout<<std::fixed<<std::setprecision(2);
  for (unsigned i=0; i<topics.size(); ++i) {
    const auto& s=audit.stats(i);
    std::cout<<topics[i]<<" unique_hz="<<double(s.unique)/seconds
             <<" missing="<<count-s.unique<<" duplicate="<<s.duplicates
             <<" reordered="<<s.reordered<<" off_grid="<<s.off_grid
             <<" late_or_early="<<s.late<<" empty="<<s.empty
             <<" max_age_ms="<<s.max_age/1e6<<" max_gap_ms="<<s.max_gap/1e6<<'\n';
  }
  const bool ok=rclcpp::ok() && node->now().nanoseconds()>=finish && audit.passed();
  std::cout<<"complete_windows="<<audit.complete()<<"/"<<count<<" "<<(ok?"PASS":"FAIL")<<std::endl;
  rclcpp::shutdown();
  return ok?0:1;
}
