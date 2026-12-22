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

#ifndef GRID_MAP_LOADER__LANELET_MASK_HPP_
#define GRID_MAP_LOADER__LANELET_MASK_HPP_

#include <cstdint>
#include <vector>

namespace autoware::map_loader
{
struct Point2d
{
  double x;
  double y;
};
using Polygon2d = std::vector<Point2d>;
using DrivableMask = std::vector<std::uint8_t>;

struct GridGeometry
{
  std::uint32_t width;
  std::uint32_t height;
  double resolution;
  double origin_x;
  double origin_y;
  double origin_yaw;
};

// Rasterize the union of map-frame polygons at cell centers, in OccupancyGrid row order.
// The even-odd scanline rule uses half-open edges/intervals. 1 = inside, 0 = outside.
DrivableMask rasterize_drivable_area(
  const GridGeometry & geometry, const std::vector<Polygon2d> & polygons);

// Set outside cells to 100, preserving all inside values (including unknown and obstacles).
// Can be used either before inflation (occupancy) or after inflation (costmap).
std::vector<std::int8_t> apply_drivable_mask(
  const std::vector<std::int8_t> & cells, const DrivableMask & mask);
}  // namespace autoware::map_loader

#endif  // GRID_MAP_LOADER__LANELET_MASK_HPP_
