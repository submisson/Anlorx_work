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

#ifndef GRID_MAP_LOADER__COSTMAP_HPP_
#define GRID_MAP_LOADER__COSTMAP_HPP_

#include <cstdint>
#include <vector>

namespace autoware::map_loader
{
// The result uses OccupancyGrid values and the same row order as the input.
std::vector<std::int8_t> make_costmap_data(
  const std::vector<std::int8_t> & occupancy, std::uint32_t width, std::uint32_t height,
  float resolution, std::int64_t obstacle_threshold, double inflation_radius);
}  // namespace autoware::map_loader

#endif  // GRID_MAP_LOADER__COSTMAP_HPP_
