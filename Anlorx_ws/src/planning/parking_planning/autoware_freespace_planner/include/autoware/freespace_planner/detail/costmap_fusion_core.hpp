// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__FREESPACE_PLANNER__DETAIL__COSTMAP_FUSION_CORE_HPP_
#define AUTOWARE__FREESPACE_PLANNER__DETAIL__COSTMAP_FUSION_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace autoware::freespace_planner::detail
{
struct Point2D
{
  double x;
  double y;
};

// The ROS wrapper validates grid sizes and computes this planar projection.
// Coordinates and half-edges are in global grid cell units, not meters.
inline void fuseProjectedCells(
  std::vector<std::int8_t> & local_data, std::uint32_t local_width,
  std::uint32_t local_height, const std::vector<std::int8_t> & global_data,
  std::uint32_t global_width, std::uint32_t global_height, Point2D base,
  Point2D u, Point2D v, double ratio, int global_obstacle_threshold,
  bool outside_global_costmap_is_obstacle)
{
  constexpr double kEpsilon = 1e-9;
  const double hx = std::abs(u.x) + std::abs(v.x);
  const double hy = std::abs(u.y) + std::abs(v.y);
  if (!std::isfinite(base.x) || !std::isfinite(base.y) || !std::isfinite(hx) ||
    !std::isfinite(hy)) {
    throw std::invalid_argument("Costmap projection overflow");
  }
  const double gw = global_width;
  const double gh = global_height;
  for (std::uint32_t y = 0; y < local_height; ++y) {
    for (std::uint32_t x = 0; x < local_width; ++x) {
      auto & cost = local_data[static_cast<std::size_t>(y) * local_width + x];
      if (cost < 0 || cost >= 100) {
        continue;
      }
      const Point2D center{
        base.x + u.x * (2.0 * x + 1.0) + v.x * (2.0 * y + 1.0),
        base.y + u.y * (2.0 * x + 1.0) + v.y * (2.0 * y + 1.0)};
      const double min_x = center.x - hx;
      const double max_x = center.x + hx;
      const double min_y = center.y - hy;
      const double max_y = center.y + hy;
      if (!std::isfinite(min_x) || !std::isfinite(max_x) || !std::isfinite(min_y) ||
        !std::isfinite(max_y)) {
        throw std::invalid_argument("Costmap cell projection overflow");
      }
      if (outside_global_costmap_is_obstacle &&
        (min_x < -kEpsilon || min_y < -kEpsilon || max_x > gw + kEpsilon ||
        max_y > gh + kEpsilon)) {
        cost = 100;
        continue;
      }
      // Clamp before converting to integers, including cells wholly outside the map.
      const auto x0 = static_cast<std::uint32_t>(
        std::floor(std::clamp(min_x + kEpsilon, 0.0, gw)));
      const auto x1 = static_cast<std::uint32_t>(
        std::ceil(std::clamp(max_x - kEpsilon, 0.0, gw)));
      const auto y0 = static_cast<std::uint32_t>(
        std::floor(std::clamp(min_y + kEpsilon, 0.0, gh)));
      const auto y1 = static_cast<std::uint32_t>(
        std::ceil(std::clamp(max_y - kEpsilon, 0.0, gh)));
      // Separating axis test: x/y overlap is provided by the bounding box above;
      // test the remaining two axes to avoid overblocking rotated grid cells.
      for (auto gy = y0; gy < y1 && cost != 100; ++gy) {
        for (auto gx = x0; gx < x1; ++gx) {
          const int g = global_data[static_cast<std::size_t>(gy) * global_width + gx];
          if (g >= 0 && g < global_obstacle_threshold) {
            continue;
          }
          const double dx = gx + 0.5 - center.x;
          const double dy = gy + 0.5 - center.y;
          const auto overlaps = [dx, dy, ratio](const Point2D & axis) {
            const double ax = axis.x * 2.0 / ratio;
            const double ay = axis.y * 2.0 / ratio;
            return std::abs(dx * ax + dy * ay) <
                   ratio / 2.0 + (std::abs(ax) + std::abs(ay)) / 2.0 - kEpsilon;
          };
          if (overlaps(u) && overlaps(v)) {
            cost = 100;  // independent of the local planner's obstacle threshold
            break;
          }
        }
      }
    }
  }
}
}  // namespace autoware::freespace_planner::detail
#endif  // AUTOWARE__FREESPACE_PLANNER__DETAIL__COSTMAP_FUSION_CORE_HPP_
