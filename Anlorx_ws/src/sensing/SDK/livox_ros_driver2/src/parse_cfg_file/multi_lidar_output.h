// SPDX-License-Identifier: MIT
#ifndef LIVOX_MULTI_LIDAR_OUTPUT_H_
#define LIVOX_MULTI_LIDAR_OUTPUT_H_

#include <algorithm>
#include <arpa/inet.h>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include "rapidjson/document.h"
#include "rapidjson/istreamwrapper.h"

namespace livox_ros {

struct CloudFilter {
  bool enabled = false;
  double range_min = 0.0;  // metres, 3D Euclidean distance
  double range_max = 200.0;
  double azimuth_min = -180.0;  // degrees, CCW from +X toward +Y
  double azimuth_max = 180.0;
  double elevation_min = -90.0;
  double elevation_max = 90.0;
  bool exclude_azimuth = false;

  static double Normalize(double deg) {
    deg = std::fmod(deg, 360.0);
    return deg < 0.0 ? deg + 360.0 : deg;
  }

  bool Accept(double x, double y, double z) const {
    if (!enabled) return true;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
    const double d2 = x*x + y*y + z*z;
    if (d2 < range_min*range_min || d2 > range_max*range_max || d2 == 0.0) return false;
    constexpr double rad_to_deg = 57.2957795130823208768;
    const double span = azimuth_max - azimuth_min;
    bool inside = std::abs(span) >= 360.0;
    if (!inside) {
      const double angle = std::atan2(y, x) * rad_to_deg;
      const double delta = Normalize(angle - azimuth_min);
      inside = delta <= Normalize(span) + 1e-9 || delta >= 360.0 - 1e-9;
    }
    if (inside == exclude_azimuth) return false;
    const double elevation = std::atan2(z, std::hypot(x, y)) * rad_to_deg;
    return elevation >= elevation_min - 1e-9 && elevation <= elevation_max + 1e-9;
  }
};

struct LidarOutputConfig {
  std::string ip, frame_id, imu_frame_id, point_topic, imu_topic;
  CloudFilter filter;
};
using LidarOutputConfigs = std::unordered_map<uint32_t, LidarOutputConfig>;

namespace multi_config_detail {
inline rapidjson::Document ReadJson(const std::string& path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("Cannot open config: " + path);
  rapidjson::IStreamWrapper input(stream);
  rapidjson::Document doc;
  doc.ParseStream(input);
  if (doc.HasParseError() || !doc.IsObject())
    throw std::runtime_error("Invalid JSON object: " + path);
  return doc;
}
inline const rapidjson::Value& Array(const rapidjson::Value& obj, const char* key) {
  if (!obj.IsObject() || !obj.HasMember(key) || !obj[key].IsArray() || obj[key].Empty())
    throw std::runtime_error(std::string("Missing/nonempty array required: ") + key);
  return obj[key];
}
inline std::string Str(const rapidjson::Value& obj, const char* key,
                       const std::string& fallback = "", bool required = false) {
  if (!obj.HasMember(key)) {
    if (required) throw std::runtime_error(std::string("Missing field: ") + key);
    return fallback;
  }
  if (!obj[key].IsString()) throw std::runtime_error(std::string("Expected string: ") + key);
  std::string value(obj[key].GetString(), obj[key].GetStringLength());
  if (value.find('\0') != std::string::npos || (required && value.empty()))
    throw std::runtime_error(std::string("Invalid string: ") + key);
  return value;
}
inline double Num(const rapidjson::Value& obj, const char* key, double fallback) {
  if (!obj.HasMember(key)) return fallback;
  if (!obj[key].IsNumber() || !std::isfinite(obj[key].GetDouble()))
    throw std::runtime_error(std::string("Expected finite number: ") + key);
  return obj[key].GetDouble();
}
inline bool Bool(const rapidjson::Value& obj, const char* key, bool fallback) {
  if (!obj.HasMember(key)) return fallback;
  if (!obj[key].IsBool()) throw std::runtime_error(std::string("Expected boolean: ") + key);
  return obj[key].GetBool();
}
inline uint32_t Handle(const std::string& ip) {
  in_addr addr{};
  if (inet_pton(AF_INET, ip.c_str(), &addr) != 1)
    throw std::runtime_error("Invalid IPv4: " + ip);
  return addr.s_addr;  // same network byte order as driver IpStringToNum
}
inline void Frame(const std::string& frame) {
  if (frame.empty() || frame.front() == '/' || frame.find_first_of(" \t\r\n") != std::string::npos)
    throw std::runtime_error("Invalid frame_id: " + frame);
}
inline void Topic(const std::string& topic, std::set<std::string>& used) {
  if (topic.empty() || topic.front() != '/' || !used.insert(topic).second)
    throw std::runtime_error("Topic must be absolute and unique: " + topic);
  // ROS 2 create_publisher performs remaining ROS topic-name validation.
}
}  // namespace multi_config_detail

// Separate ROS config avoids passing driver-specific fields to the SDK parser.
inline LidarOutputConfigs LoadLidarOutputConfigs(const std::string& path,
                                                 const std::string& sdk_path,
                                                 size_t max_lidars) {
  using namespace multi_config_detail;
  auto sdk = ReadJson(sdk_path);
  std::set<uint32_t> sdk_handles;
  for (const auto& entry : Array(sdk, "lidar_configs").GetArray()) {
    if (!entry.IsObject()) throw std::runtime_error("Invalid SDK lidar entry");
    const auto ip = Str(entry, "ip", "", true);
    if (!sdk_handles.insert(Handle(ip)).second) throw std::runtime_error("Duplicate SDK IP: " + ip);
    if (entry.HasMember("extrinsic_parameter")) {
      const auto& ext = entry["extrinsic_parameter"];
      if (!ext.IsObject()) throw std::runtime_error("Invalid extrinsic_parameter: " + ip);
      for (const char* key : {"roll", "pitch", "yaw", "x", "y", "z"}) {
        if (Num(ext, key, 0.0) != 0.0)
          throw std::runtime_error("Multi-lidar local frames require zero SDK extrinsics; use TF: " + ip);
      }
    }
  }
  if (sdk_handles.size() > max_lidars) throw std::runtime_error("Too many lidar devices");
  auto doc = ReadJson(path);
  LidarOutputConfigs configs;
  std::set<std::string> topics;
  std::set<std::string> frames;
  for (const auto& entry : Array(doc, "lidars").GetArray()) {
    if (!entry.IsObject()) throw std::runtime_error("Invalid ROS lidar entry");
    LidarOutputConfig c;
    c.ip = Str(entry, "ip", "", true);
    const auto handle = Handle(c.ip);
    if (!sdk_handles.count(handle) || configs.count(handle))
      throw std::runtime_error("Unknown or duplicate ROS lidar IP: " + c.ip);
    c.frame_id = Str(entry, "frame_id", "", true);
    c.imu_frame_id = Str(entry, "imu_frame_id", c.frame_id);
    Frame(c.frame_id); Frame(c.imu_frame_id);
    if (!frames.insert(c.frame_id).second ||
        (c.imu_frame_id != c.frame_id && !frames.insert(c.imu_frame_id).second))
      throw std::runtime_error("Frame shared between lidars: " + c.ip);
    c.point_topic = Str(entry, "point_topic", "", true);
    c.imu_topic = Str(entry, "imu_topic", "", true);
    Topic(c.point_topic, topics); Topic(c.imu_topic, topics);
    if (entry.HasMember("filter")) {
      const auto& f = entry["filter"];
      if (!f.IsObject()) throw std::runtime_error("Invalid filter: " + c.ip);
      auto& v = c.filter;
      v.enabled = Bool(f, "enabled", v.enabled);
      v.range_min = Num(f, "range_min", v.range_min);
      v.range_max = Num(f, "range_max", v.range_max);
      v.azimuth_min = Num(f, "azimuth_min", v.azimuth_min);
      v.azimuth_max = Num(f, "azimuth_max", v.azimuth_max);
      v.elevation_min = Num(f, "elevation_min", v.elevation_min);
      v.elevation_max = Num(f, "elevation_max", v.elevation_max);
      const auto mode = Str(f, "azimuth_mode", "keep");
      if (mode != "keep" && mode != "exclude") throw std::runtime_error("Invalid azimuth_mode: " + c.ip);
      v.exclude_azimuth = mode == "exclude";
      if (v.range_min < 0 || v.range_max < v.range_min || v.range_max > 1e9 ||
          std::abs(v.azimuth_min) > 360 || std::abs(v.azimuth_max) > 360 ||
          v.elevation_min < -90 || v.elevation_max > 90 || v.elevation_min > v.elevation_max)
        throw std::runtime_error("Invalid filter bounds: " + c.ip);
    }
    configs.emplace(handle, std::move(c));
  }
  if (configs.size() != sdk_handles.size()) throw std::runtime_error("SDK and ROS lidar IP lists must match");
  return configs;
}

// Compact in place; never rebase timestamps or change surviving point attributes.
template<typename Packet>
inline void FilterPacket(Packet& pkg, const CloudFilter& filter) {
  if (filter.enabled) {
    auto& points = pkg.points;
    points.erase(std::remove_if(points.begin(), points.end(), [&filter](const auto& p) {
      return !filter.Accept(p.x, p.y, p.z);
    }), points.end());
  }
  pkg.points_num = static_cast<uint32_t>(pkg.points.size());
}
}  // namespace livox_ros
#endif
