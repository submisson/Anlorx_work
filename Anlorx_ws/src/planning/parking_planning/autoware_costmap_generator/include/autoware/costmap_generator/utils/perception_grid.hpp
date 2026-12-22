// Copyright 2026 The Autoware Contributors
// SPDX-License-Identifier: Apache-2.0

#ifndef AUTOWARE__COSTMAP_GENERATOR__UTILS__PERCEPTION_GRID_HPP_
#define AUTOWARE__COSTMAP_GENERATOR__UTILS__PERCEPTION_GRID_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::costmap_generator
{
// The 4WS laserscan grid is axis aligned in map. Never interpret a rotated grid as axis aligned.
struct PerceptionGridView
{
  std::uint32_t width;
  std::uint32_t height;
  double resolution;
  double origin_x;
  double origin_y;
  const std::vector<std::int8_t> & cells;

  bool valid() const
  {
    return width && height && std::isfinite(resolution) && resolution > 0.0 &&
           std::isfinite(origin_x) && std::isfinite(origin_y) &&
           static_cast<std::uint64_t>(width) * height == cells.size() &&
           std::all_of(cells.begin(), cells.end(), [](auto v) { return v >= -1 && v <= 100; });
  }

  // grid_map index (0,0) is at the upper right. OccupancyGrid starts at the lower left.
  // The local map uses setPosition(), never circular-buffer moves. Visit all overlapping
  // cells so downsampling cannot discard a narrow obstacle at a cell boundary.
  template <class Matrix>
  bool project(
    Matrix & layer, double center_x, double center_y, double step, float low, float high) const
  {
    if (
      !valid() || !std::isfinite(step) || step <= 0.0 || !std::isfinite(center_x) ||
      !std::isfinite(center_y) || layer.rows() <= 0 || layer.cols() <= 0) {
      return false;
    }
    const double right = center_x + step * layer.rows() / 2.0;
    const double top = center_y + step * layer.cols() / 2.0;
    const double left = right - step * layer.rows();
    const double bottom = top - step * layer.cols();
    if (
      left < origin_x || bottom < origin_y || right > origin_x + width * resolution ||
      top > origin_y + height * resolution) {
      return false;
    }
    const auto index = [](double v, std::uint32_t count) {
      return static_cast<std::size_t>(std::clamp(v, 0.0, static_cast<double>(count)));
    };
    for (int col = 0; col < layer.cols(); ++col) {
      const auto y0 = index(std::floor((top - (col + 1) * step - origin_y) / resolution), height);
      const auto y1 = index(std::ceil((top - col * step - origin_y) / resolution), height);
      for (int row = 0; row < layer.rows(); ++row) {
        const auto x0 = index(std::floor((right - (row + 1) * step - origin_x) / resolution), width);
        const auto x1 = index(std::ceil((right - row * step - origin_x) / resolution), width);
        bool blocked = x0 >= x1 || y0 >= y1;
        for (auto y = y0; y < y1 && !blocked; ++y) {
          for (auto x = x0; x < x1; ++x) {
            const auto cost = cells[y * width + x];
            // Nav2 unknown is -1. Autoware encodes NO_INFORMATION as 50. The parking
            // planner treats 100 as lethal, so never pass through raw 1..99 probabilities.
            if (cost < 0 || cost >= 50) {
              blocked = true;
              break;
            }
          }
        }
        layer(row, col) = blocked ? high : low;
      }
    }
    return true;
  }
};
}  // namespace autoware::costmap_generator

#endif  // AUTOWARE__COSTMAP_GENERATOR__UTILS__PERCEPTION_GRID_HPP_
