// Copyright 2026 The Autoware Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "lanelet_mask.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace autoware::map_loader
{
namespace
{
// First cell index whose center is >= coordinate, clipped to [0, size].
std::size_t cell_begin(const double coordinate, const std::uint32_t size)
{
  return static_cast<std::size_t>(
    std::clamp(std::ceil(coordinate - 0.5), 0.0, static_cast<double>(size)));
}
}  // namespace

DrivableMask rasterize_drivable_area(
  const GridGeometry & geometry, const std::vector<Polygon2d> & polygons)
{
  const auto & g = geometry;
  const auto cell_count = static_cast<std::uint64_t>(g.width) * g.height;
  if (
    g.width == 0 || g.height == 0 || cell_count > std::numeric_limits<std::size_t>::max() ||
    !std::isfinite(g.resolution) || g.resolution <= 0.0 || !std::isfinite(g.origin_x) ||
    !std::isfinite(g.origin_y) || !std::isfinite(g.origin_yaw)) {
    throw std::invalid_argument("Invalid grid geometry for Lanelet rasterization");
  }

  DrivableMask mask(static_cast<std::size_t>(cell_count), 0);
  const double c = std::cos(g.origin_yaw);
  const double s = std::sin(g.origin_yaw);
  for (const auto & polygon : polygons) {
    if (polygon.size() < 3) {
      throw std::invalid_argument("Drivable polygon must have at least three points");
    }
    Polygon2d local;
    local.reserve(polygon.size());
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -min_y;
    for (const auto & point : polygon) {
      const double dx = point.x - g.origin_x;
      const double dy = point.y - g.origin_y;
      // Inverse of the OccupancyGrid origin pose, then meters -> cells.
      const Point2d q{(c * dx + s * dy) / g.resolution, (-s * dx + c * dy) / g.resolution};
      if (!std::isfinite(q.x) || !std::isfinite(q.y)) {
        throw std::invalid_argument("Non-finite Lanelet polygon coordinate");
      }
      local.push_back(q);
      min_y = std::min(min_y, q.y);
      max_y = std::max(max_y, q.y);
    }

    std::vector<double> intersections;
    intersections.reserve(local.size());
    for (auto y = cell_begin(min_y, g.height); y < cell_begin(max_y, g.height); ++y) {
      const double scan_y = static_cast<double>(y) + 0.5;
      intersections.clear();
      for (std::size_t i = 0; i < local.size(); ++i) {
        const auto & a = local[i];
        const auto & b = local[(i + 1) % local.size()];
        // Half-open edge selection avoids counting a shared vertex twice.
        if ((a.y <= scan_y && scan_y < b.y) || (b.y <= scan_y && scan_y < a.y)) {
          const double x = a.x + (scan_y - a.y) / (b.y - a.y) * (b.x - a.x);
          if (!std::isfinite(x)) {
            throw std::invalid_argument("Non-finite Lanelet scanline intersection");
          }
          intersections.push_back(x);
        }
      }
      std::sort(intersections.begin(), intersections.end());
      if (intersections.size() % 2 != 0) {
        throw std::invalid_argument("Unpaired Lanelet polygon scanline intersection");
      }
      const auto row_offset = y * g.width;
      for (std::size_t i = 0; i < intersections.size(); i += 2) {
        const auto first = cell_begin(intersections[i], g.width);
        const auto last = cell_begin(intersections[i + 1], g.width);
        std::fill_n(mask.begin() + row_offset + first, last - first, std::uint8_t{1});
      }
    }
  }
  return mask;
}

std::vector<std::int8_t> apply_drivable_mask(
  const std::vector<std::int8_t> & cells, const DrivableMask & mask)
{
  if (cells.size() != mask.size()) {
    throw std::invalid_argument("Drivable mask and grid size do not match");
  }
  auto result = cells;
  for (std::size_t i = 0; i < mask.size(); ++i) {
    if (mask[i] == 0) {
      result[i] = 100;
    }
  }
  return result;
}
}  // namespace autoware::map_loader
