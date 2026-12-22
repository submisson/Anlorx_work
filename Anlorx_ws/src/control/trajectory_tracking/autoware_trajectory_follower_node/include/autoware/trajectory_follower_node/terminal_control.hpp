// Copyright 2026 Anlorx
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

namespace autoware::motion::control::trajectory_follower_node
{
// Inputs and outputs use SI units and refer to the axle midpoint.
struct TerminalMotion
{
  double velocity{0.0};
  double steering{0.0};
  double yaw_rate{0.0};
  bool rotating{false};
};

template <typename Quaternion>
bool validOrientation(const Quaternion & q)
{
  const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::abs(norm_sq - 1.0) < 1.e-3;
}

// Use only the remaining forward trajectory. Stops behind the ego vehicle
// (including the start of the path) must not mask the intended final stop.
// A zero-speed tail may authorize a turn when already at the requested XY,
// but must never authorize creeping past an earlier stop.
template <typename Points, typename Position>
std::optional<double> approachSpeedLimit(
  const Points & points, const Position & ego, const Position & goal, double radius)
{
  const auto distance = [](const auto & a, const auto & b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  };
  if (
    points.empty() || !(radius > 0.0 && radius <= 0.03) ||
    !(distance(points.back().pose.position, goal) <= radius)) {
    return std::nullopt;
  }
  std::size_t nearest = 0;
  double best = distance(ego, points.front().pose.position);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto d = distance(ego, points[i].pose.position);
    if (!std::isfinite(d) || !std::isfinite(points[i].longitudinal_velocity_mps)) {
      return std::nullopt;
    }
    if (d < best) {
      best = d;
      nearest = i;
    }
  }
  if (points.back().longitudinal_velocity_mps != 0.0F) return std::nullopt;
  if (distance(ego, goal) <= radius) {
    // At the final position a stopped tail is valid, but a path that still
    // departs from the goal (e.g. an intermediate stop on a loop) is not.
    for (std::size_t i = nearest; i < points.size(); ++i) {
      if (distance(points[i].pose.position, goal) > radius && i != nearest) {
        return std::nullopt;
      }
      if (points[i].longitudinal_velocity_mps < 0.0F) return std::nullopt;
    }
    return 0.0;
  }
  if (points.size() < 2) return std::nullopt;
  // Between the last two samples the nearest sample may already be the stop.
  if (nearest > 0 && distance(points[nearest].pose.position, goal) <= radius) --nearest;
  double limit = 0.20;
  for (std::size_t i = nearest; i < points.size(); ++i) {
    const auto & point = points[i];
    const double v = point.longitudinal_velocity_mps;
    if (v < 0.0) return std::nullopt;
    if (v <= 1.e-4) {
      if (i == nearest || distance(point.pose.position, goal) > radius) return std::nullopt;
      for (std::size_t j = i + 1; j < points.size(); ++j) {
        if (
          points[j].longitudinal_velocity_mps != 0.0F ||
          distance(points[j].pose.position, goal) > radius) return std::nullopt;
      }
      return limit;
    }
    limit = std::min(limit, v);
  }
  return std::nullopt;
}

class TerminalControl
{
public:
  void interrupt()
  {
    stop_timer_active_ = false;
  }

  void reset()
  {
    interrupt();
    rotating_ = false;
  }

  TerminalMotion step(
    double now, double forward, double left, double yaw_error, double speed, double yaw_speed,
    double radius, double yaw_tolerance, double length, double steer_limit, double speed_limit)
  {
    const double distance = std::hypot(forward, left);
    if (
      !std::isfinite(now + distance + yaw_error + speed + yaw_speed + speed_limit + length) ||
      !(radius > 0.0 && radius <= 0.03 && yaw_tolerance > 0.0 && yaw_tolerance <= 3.141592654) ||
      !(length > 0.0 && steer_limit > 0.0 && steer_limit < 1.570796327) ||
      speed < 0.0 || yaw_speed < 0.0 || speed_limit < 0.0) {
      interrupt();
      return {};
    }
    if (distance > radius) {
      interrupt();
      // Never translate after starting a spin, or reverse across the stop point.
      if (rotating_ || forward <= 0.0 || speed_limit <= 0.0) return {};
      const double curvature = 2.0 * left / (distance * distance);
      const double delta = std::clamp(std::atan(length * curvature), -steer_limit, steer_limit);
      const double velocity = std::min({speed_limit, 0.20, 0.7 * distance});
      return {velocity, delta, 0.0, false};
    }

    if (stop_timer_active_ && (now < last_update_ || now - last_update_ > 0.2)) {
      interrupt();
    }
    last_update_ = now;
    if (speed > 0.01 || yaw_speed > 0.4 || (!stop_timer_active_ && yaw_speed > 0.01)) {
      interrupt();
      return {};
    }
    if (!stop_timer_active_) {
      stopped_since_ = now;
      stop_timer_active_ = true;
    }
    if (now - stopped_since_ < 0.25) {
      if (yaw_speed > 0.01) interrupt();
      return {};
    }
    if (!rotating_ && yaw_speed > 0.01) {
      interrupt();
      return {};
    }
    rotating_ = true;
    yaw_error = std::atan2(std::sin(yaw_error), std::cos(yaw_error));
    const double rate = std::abs(yaw_error) <= yaw_tolerance
                          ? 0.0 : std::clamp(1.2 * yaw_error, -0.30, 0.30);
    return {0.0, 0.0, rate, true};
  }

private:
  bool rotating_{false};
  bool stop_timer_active_{false};
  double stopped_since_{0.0};
  double last_update_{0.0};
};
}  // namespace autoware::motion::control::trajectory_follower_node
