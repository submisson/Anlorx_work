// SPDX-License-Identifier: MIT
#include "parse_cfg_file/multi_lidar_output.h"
#include <cassert>
#include <cstdio>
#include <iostream>
#include <limits>
#include <vector>
#include <unistd.h>

using namespace livox_ros;
struct Point { double x, y, z; uint64_t time; int tag; };
struct Packet { uint64_t base_time; uint32_t points_num; std::vector<Point> points; };

int main(int argc, char** argv) {
  assert(argc == 3);
  auto configs = LoadLidarOutputConfigs(argv[1], argv[2], 32);
  assert(configs.size() == 4);
  const auto& front = configs.at(inet_addr("192.168.86.201"));
  const auto& rear = configs.at(inet_addr("192.168.86.202"));
  const auto& left = configs.at(inet_addr("192.168.86.203"));
  const auto& right = configs.at(inet_addr("192.168.86.204"));
  assert(front.frame_id == "lidar_front_link" && rear.frame_id == "lidar_rear_link");
  assert(left.frame_id == "lidar_left_link" && right.frame_id == "lidar_right_link");
  assert(front.point_topic != rear.point_topic && rear.point_topic != left.point_topic &&
         left.point_topic != right.point_topic);
  auto f = front.filter;
  f.enabled = true;
  assert(f.Accept(1,0,0) && !f.Accept(-1,0,0));
  assert(f.Accept(0,1,0) && f.Accept(0,-1,0));
  assert(f.Accept(.3,0,0) && f.Accept(40,0,0));
  assert(!f.Accept(.29,0,0) && !f.Accept(40.01,0,0));
  assert(!f.Accept(0,0,0) && !f.Accept(std::numeric_limits<double>::quiet_NaN(),0,0));
  assert(!f.Accept(30,0,30)); // 3D distance, not XY
  auto rear_filter = rear.filter;
  rear_filter.enabled = true;
  assert(rear_filter.Accept(-1,0,0) && !rear_filter.Accept(1,0,0));
  assert(rear_filter.Accept(-1,-.01,0) && rear_filter.Accept(-1,.01,0));
  f.azimuth_min = 170; f.azimuth_max = -170;
  assert(f.Accept(-1,.1,0) && f.Accept(-1,-.1,0) && !f.Accept(1,0,0));
  f.azimuth_min = 350; f.azimuth_max = 10;
  assert(f.Accept(1,.1,0) && f.Accept(1,-.1,0) && !f.Accept(-1,0,0));
  f.azimuth_min = -180; f.azimuth_max = 180;
  assert(f.Accept(-1,0,0) && f.Accept(1,0,0));
  f.azimuth_min = 0; f.azimuth_max = 360;
  assert(f.Accept(-1,0,0) && f.Accept(1,0,0));
  f.azimuth_min = -90; f.azimuth_max = 90; f.exclude_azimuth = true;
  assert(!f.Accept(1,0,0) && f.Accept(-1,0,0));
  f.exclude_azimuth = false; f.elevation_min = -10; f.elevation_max = 10;
  assert(f.Accept(1,0,0) && !f.Accept(1,0,1));
  Packet p{100, 3, {{-1,0,0,100,1},{1,0,0,110,2},{2,0,0,120,3}}};
  auto raw = p;
  FilterPacket(p, f);
  assert(p.base_time == 100 && p.points_num == 2 && p.points[0].time == 110 && p.points[1].tag == 3);
  assert(raw.points_num == 3 && raw.points[0].time == 100);
  FilterPacket(p, rear_filter);
  assert(p.points.empty() && p.points_num == 0 && p.base_time == 100);
  f.enabled = false; FilterPacket(raw, f); assert(raw.points_num == 3);

  // Bad config rejection: use a temporary file and remove it automatically.
  char name[] = "/tmp/livox_output_test_XXXXXX";
  int fd = mkstemp(name); assert(fd >= 0); close(fd);
  auto reject = [&](const std::string& json, const char* sdk_path, bool bad_sdk=false) {
    std::ofstream(name) << json;
    bool failed = false;
    try { LoadLidarOutputConfigs(bad_sdk ? argv[1] : name, bad_sdk ? name : sdk_path, 32); }
    catch (const std::runtime_error&) { failed = true; }
    assert(failed);
  };
  reject("{}", argv[2]);
  reject(R"({"lidars":[{"ip":"192.168.86.201","frame_id":"x","point_topic":"/p","imu_topic":"/p"}]})", argv[2]);
  reject(R"({"lidars":[{"ip":"192.168.86.201","frame_id":"x","point_topic":"/p","imu_topic":"/i","filter":{"range_min":5,"range_max":1}}]})", argv[2]);
  reject(R"({"lidars":[{"ip":"192.168.86.203","frame_id":"x","point_topic":"/p","imu_topic":"/i"}]})", argv[2]);
  reject(R"({"lidar_configs":[{"ip":"192.168.86.201","extrinsic_parameter":{"x":1}}]})", argv[2], true);
  std::remove(name);
  std::cout << "All multi-lidar configuration/filter tests passed.\n";
}
