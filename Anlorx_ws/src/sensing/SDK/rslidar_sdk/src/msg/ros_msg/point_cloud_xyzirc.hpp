#pragma once

#include "msg/rs_msg/lidar_point_cloud_msg.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <cmath>
#include <cstddef>
#include <cstring>

namespace robosense
{
namespace lidar
{
// Autoware PointXYZIRC wire layout. Copy the complete record to avoid
// unaligned writes into the PointCloud2 byte vector.
struct PointXYZIRC
{
  float x, y, z;
  uint8_t intensity;
  uint8_t return_type;
  uint16_t channel;
};
static_assert(sizeof(PointXYZIRC) == 16 && offsetof(PointXYZIRC, intensity) == 12 &&
              offsetof(PointXYZIRC, return_type) == 13 && offsetof(PointXYZIRC, channel) == 14,
              "Unexpected PointXYZIRC layout");

inline sensor_msgs::msg::PointCloud2 toRosXYZIRC(
    const LidarPointCloudMsg& cloud, const std::string& frame_id, bool send_by_rows)
{
  using Field = sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 msg;
  msg.fields.reserve(6);
  auto field = [&](const char* name, uint32_t offset, uint8_t type) {
    Field f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    msg.fields.push_back(f);
  };
  field("x", offsetof(PointXYZIRC, x), Field::FLOAT32);
  field("y", offsetof(PointXYZIRC, y), Field::FLOAT32);
  field("z", offsetof(PointXYZIRC, z), Field::FLOAT32);
  field("intensity", offsetof(PointXYZIRC, intensity), Field::UINT8);
  field("return_type", offsetof(PointXYZIRC, return_type), Field::UINT8);
  field("channel", offsetof(PointXYZIRC, channel), Field::UINT16);

  msg.header.frame_id = frame_id;
  msg.header.stamp.sec = static_cast<int32_t>(std::floor(cloud.timestamp));
  msg.header.stamp.nanosec = static_cast<uint32_t>(
      std::round((cloud.timestamp - msg.header.stamp.sec) * 1e9));
  if (msg.header.stamp.nanosec == 1000000000u)
  {
    ++msg.header.stamp.sec;
    msg.header.stamp.nanosec = 0;
  }
  const uint16_t one = 1;
  msg.is_bigendian = *reinterpret_cast<const uint8_t*>(&one) == 0;
  msg.is_dense = cloud.is_dense;
  const bool organized = cloud.height > 1 && size_t(cloud.width) * cloud.height == cloud.points.size();
  const bool transpose = organized && send_by_rows;
  msg.width = organized ? (transpose ? cloud.width : cloud.height) : cloud.points.size();
  msg.height = organized ? (transpose ? cloud.height : cloud.width) : 1;
  msg.point_step = sizeof(PointXYZIRC);
  msg.row_step = msg.width * msg.point_step;
  msg.data.resize(cloud.points.size() * msg.point_step);

  for (size_t i = 0; i < cloud.points.size(); ++i)
  {
    const size_t index = transpose ? (i % cloud.width) * cloud.height + i / cloud.width : i;
    const auto& p = cloud.points[index];
    const PointXYZIRC point{p.x, p.y, p.z, p.intensity, p.return_type, p.ring};
    std::memcpy(msg.data.data() + i * msg.point_step, &point, sizeof(point));
  }
  return msg;
}
}  // namespace lidar
}  // namespace robosense
