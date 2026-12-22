#include "perception_audit.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

using namespace std::chrono_literals;
using mid360::PerceptionStats;

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("check_4ws_perception");
  const auto seconds=node->declare_parameter<int64_t>("duration_sec",60);
  if (seconds<1 || seconds>3600) {
    RCLCPP_ERROR(node->get_logger(),"duration_sec must be in [1,3600]");
    rclcpp::shutdown();
    return 2;
  }
  struct Topic {const char *name, *type; bool aligned;};
  constexpr Topic topics[]={
    {"/sensing/lidar/concatenated/pointcloud","sensor_msgs/msg/PointCloud2",true},
    {"/perception/occupancy_grid_map/map","nav_msgs/msg/OccupancyGrid",true},
    {"/perception/obstacle_segmentation/pointcloud","sensor_msgs/msg/PointCloud2",true},
    {"/perception/object_recognition/detection/clustering/objects",
     "autoware_perception_msgs/msg/DetectedObjects",true},
    {"/perception/object_recognition/objects","autoware_perception_msgs/msg/PredictedObjects",false}
  };
  std::array<PerceptionStats,std::size(topics)> stats{};
  constexpr auto period=PerceptionStats::period;
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subs;
  int64_t first=0,end=0;
  try {
    for (size_t i=0;i<stats.size();++i) {
      subs.push_back(node->create_generic_subscription(
        topics[i].name,topics[i].type,rclcpp::SensorDataQoS().keep_last(1),
        [&,i](std::shared_ptr<rclcpp::SerializedMessage> msg) {
          const auto rx=std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          const auto &raw=msg->get_rcl_serialized_message();
          stats[i].observe(mid360::header_stamp(raw.buffer,raw.buffer_length),
            node->now().nanoseconds(),rx,first,end,topics[i].aligned);
        }));
    }
  } catch(const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(),"Check sourced Autoware message packages: %s",e.what());
    rclcpp::shutdown();
    return 2;
  }
  first=(node->now().nanoseconds()/period+31)*period;
  end=first+seconds*1000000000LL;
  const auto finish=end+1000000000LL;
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(seconds+6);
  const auto expected=static_cast<size_t>(seconds*10);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::cout<<"Checking "<<expected<<" perception windows after 3 s discovery"<<std::endl;
  while (rclcpp::ok() && node->now().nanoseconds()<finish &&
         std::chrono::steady_clock::now()<deadline) exec.spin_once(50ms);
  bool ok=rclcpp::ok() && node->now().nanoseconds()>=finish;
  std::cout<<std::fixed<<std::setprecision(2);
  for (size_t i=0;i<stats.size();++i) {
    const auto &s=stats[i];
    const bool pass=s.passed(expected,topics[i].aligned);
    ok=ok && pass;
    std::cout<<subs[i]->get_topic_name()<<" unique_hz="<<double(s.stamps.size())/seconds
      <<" count="<<s.stamps.size()<<" duplicate="<<s.duplicates<<" reordered="<<s.reordered
      <<" invalid_or_off_grid="<<s.invalid<<" late_or_early="<<s.late
      <<" max_age_ms="<<s.max_age/1e6<<" max_gap_ms="<<s.max_gap/1e6
      <<" "<<(pass?"PASS":"FAIL")<<'\n';
  }
  size_t complete=0;
  for (auto stamp=first;stamp<end;stamp+=period) {
    bool found=true;
    for(size_t i=0;i<stats.size();++i)
      if(topics[i].aligned && !stats[i].stamps.count(stamp)) found=false;
    if (found) ++complete;
  }
  ok=ok && complete==expected;
  std::cout<<"complete_windows="<<complete<<"/"<<expected<<" "<<(ok?"PASS":"FAIL")<<std::endl;
  rclcpp::shutdown();
  return ok?0:1;
}
