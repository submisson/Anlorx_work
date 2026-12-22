#include "msg/ros_msg/point_cloud_xyzirc.hpp"
#include <rs_driver/driver/decoder/decoder_RSHELIOS.hpp>
#include <iostream>
#include <stdexcept>

using namespace robosense::lidar;

static void check(bool ok, const char* what)
{
  if (!ok) throw std::runtime_error(what);
}

static PointXYZIRC readPoint(const sensor_msgs::msg::PointCloud2& msg, size_t index)
{
  PointXYZIRC point;
  std::memcpy(&point, msg.data.data() + index * msg.point_step, sizeof(point));
  return point;
}

int main()
{
  RSDecoderParam param;
  param.use_lidar_clock = true;
  param.ts_first_point = true;
  param.min_distance = 0.2f;
  param.max_distance = 200.f;
  DecoderRSHELIOS<LidarPointCloudMsg> decoder(param);
  double split_stamp = 0;
  decoder.regCallback([](const Error&) { throw std::runtime_error("Packet rejected"); },
                      [&](uint16_t, double stamp) { split_stamp = stamp; });
  decoder.point_cloud_ = std::make_shared<LidarPointCloudMsg>();
  auto& cloud = *decoder.point_cloud_;

  RSHELIOSDifopPkt difop{};
  const uint8_t difop_id[] = {0xa5, 0xff, 0, 0x5a, 0x11, 0x11, 0x55, 0x55};
  std::memcpy(difop.id, difop_id, sizeof(difop_id));
  difop.rpm = htons(600);
  // Reverse angle order so that a fabricated point-index channel would fail.
  for (int i = 0; i < 32; ++i) difop.vert_angle_cali[i].value = htons(31 - i);
  RSHELIOSMsopPkt msop{};
  const uint8_t msop_id[] = {0x55, 0xaa, 5, 0x5a};
  std::memcpy(msop.header.id, msop_id, sizeof(msop_id));
  createTimeUTCWithUs(1234250000, &msop.header.timestamp);
  for (auto& block : msop.blocks)
  {
    block.id[0] = 0xff;
    block.id[1] = 0xee;
  }
  auto& a = msop.blocks[0].channels;
  auto& b = msop.blocks[1].channels;
  a[0] = {htons(400), 255};
  b[0] = {htons(800), 7};
  a[1] = {htons(400), 11};
  b[1] = {htons(800), 90};
  a[2] = {htons(800), 14};
  a[3] = b[3] = {htons(400), 12};
  a[4] = {htons(400), 50};
  b[4] = {htons(800), 50};
  a[5] = {htons(800), 110};
  b[5] = {htons(400), 9};
  a[6] = {htons(800), 10};
  b[6] = {htons(40), 50};  // Real paired echo below the configured range.

  const auto decode = [&](uint8_t mode) {
    difop.return_mode = mode;
    decoder.processDifopPkt(reinterpret_cast<const uint8_t*>(&difop), sizeof(difop));
    decoder.processMsopPkt(reinterpret_cast<const uint8_t*>(&msop), sizeof(msop));
  };
  decode(0x04);
  decode(0x05);
  decode(0x06);
  decode(0xff);
  const size_t n = 32 * 12;
  check(cloud.points.size() == 4 * n, "packet size");
  check(cloud.points[0].return_type == 1 && cloud.points[n].return_type == 2 &&
        cloud.points[2*n].return_type == 0 && cloud.points[3*n].return_type == 0,
        "DIFOP mode must apply only to subsequent points");

  cloud.points.clear();
  decode(0x00);
  cloud.width = 12;
  cloud.height = 32;
  cloud.timestamp = cloud.points.front().timestamp;
  const auto msg = toRosXYZIRC(cloud, "rslidar", false);
  check(msg.header.frame_id == "rslidar" && msg.header.stamp.sec == 1234 &&
        msg.header.stamp.nanosec == 250000000, "header");
  check(msg.width == 32 && msg.height == 12 && !msg.is_dense && msg.point_step == 16 &&
        msg.row_step == 512 && msg.data.size() == n * 16, "organized dimensions");
  const char* names[] = {"x", "y", "z", "intensity", "return_type", "channel"};
  const uint32_t offsets[] = {0, 4, 8, 12, 13, 14};
  const uint8_t types[] = {7, 7, 7, 2, 2, 4};
  check(msg.fields.size() == 6, "field count");
  for (size_t i = 0; i < 6; ++i)
  {
    const auto& f = msg.fields[i];
    check(f.name == names[i] && f.offset == offsets[i] && f.datatype == types[i] &&
          f.count == 1, "Autoware field layout");
  }
  const auto p = readPoint(msg, 0);
  check(p.x == cloud.points[0].x && p.y == cloud.points[0].y && p.z == cloud.points[0].z &&
        p.x > 1.f && p.intensity == 255 && p.channel == 31, "coordinates, intensity and ring");
  const uint8_t expected_a[] = {3, 5, 7, 7, 0, 4, 6};
  const uint8_t expected_b[] = {6, 4, 0, 7, 0, 5, 0};
  for (size_t i = 0; i < 7; ++i)
  {
    check(readPoint(msg, i).return_type == expected_a[i] &&
          readPoint(msg, i + 32).return_type == expected_b[i], "dual echo classification");
  }
  check(std::isnan(readPoint(msg, 34).x), "missing return stays NaN");
  const auto rows = toRosXYZIRC(cloud, "rslidar", true);
  check(rows.width == 12 && rows.height == 32 && rows.row_step == 192 &&
        readPoint(rows, 1).intensity == 7 && readPoint(rows, 12).channel == 30, "row order");

  cloud.points.clear();
  msop.blocks[1].azimuth = htons(20);
  decode(0x00);
  check(split_stamp == 1234.25, "first partial scan must use the first firing time");
  check(cloud.points[0].return_type == 0 && cloud.points[32].return_type == 0,
        "different firings cannot be compared");
  cloud.points.resize(2);
  cloud.height = 1;
  cloud.width = 2;
  cloud.is_dense = true;
  const auto dense = toRosXYZIRC(cloud, "rslidar", false);
  check(dense.is_dense && dense.width == 2 && dense.height == 1 && dense.row_step == 32, "dense");
  std::cout << "RSHELIOS XYZIRC tests passed\n";
}
