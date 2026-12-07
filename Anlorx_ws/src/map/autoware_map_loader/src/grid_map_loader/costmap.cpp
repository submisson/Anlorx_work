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

#include "costmap.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace autoware::map_loader
{
namespace
{
constexpr std::int8_t kUnknown = -1;
constexpr std::int8_t kFree = 0;
constexpr std::int8_t kOccupied = 100;
constexpr auto kNoObstacle = std::numeric_limits<std::uint32_t>::max();

// Two sweeps give the distance in cells to the closest obstacle in the same column.
std::vector<std::uint32_t> vertical_distances(
  const std::vector<std::int8_t> & costs, const std::size_t width)
{
  std::vector<std::uint32_t> distances(costs.size(), kNoObstacle);
  for (std::size_t i = 0; i < costs.size(); ++i) {
    if (costs[i] == kOccupied) {
      distances[i] = 0;
    } else if (i >= width && distances[i - width] != kNoObstacle) {
      distances[i] = distances[i - width] + 1;
    }
  }
  for (std::size_t i = distances.size(); i > width; --i) {
    const auto below = distances[i - 1];
    auto & above = distances[i - 1 - width];
    if (below < above) {
      above = below + 1;
    }
  }
  return distances;
}

struct ColumnSite
{
  double x;
  double dy;
  double start_x;  // First horizontal coordinate at which this site is the closest.
};

// Each candidate column contributes the squared distance (x - site.x)^2 + site.dy^2.
// Keep only the candidates that are closest somewhere, ordered by their intersection points.
void inflate_row(
  std::int8_t * costs, const std::uint32_t * vertical, const std::size_t width,
  const double radius_cells, std::vector<ColumnSite> & sites)
{
  // MapMetaData stores resolution as float32. Include the outer ring at decimal map resolutions.
  const double cutoff = radius_cells * (1.0 + std::numeric_limits<float>::epsilon());
  sites.clear();
  for (std::size_t x = 0; x < width; ++x) {
    if (vertical[x] == kNoObstacle || vertical[x] > cutoff) {
      continue;
    }
    ColumnSite site{static_cast<double>(x), static_cast<double>(vertical[x]),
                    -std::numeric_limits<double>::infinity()};
    while (!sites.empty()) {
      const auto & left = sites.back();
      const double crossing = (left.x + site.x) / 2.0 +
                              (site.dy - left.dy) * (site.dy + left.dy) / (2.0 * (site.x - left.x));
      if (crossing > left.start_x) {
        site.start_x = crossing;
        break;
      }
      sites.pop_back();
    }
    sites.push_back(site);
  }
  if (sites.empty()) {
    return;
  }

  std::size_t nearest = 0;
  for (std::size_t x = 0; x < width; ++x) {
    const auto column = static_cast<double>(x);
    while (nearest + 1 < sites.size() && sites[nearest + 1].start_x <= column) {
      ++nearest;
    }
    if (costs[x] != kFree) {
      continue;
    }
    const auto & site = sites[nearest];
    const double dx = column - site.x;
    const double distance = std::sqrt(dx * dx + site.dy * site.dy);
    if (distance <= cutoff) {
      const double weight = std::max(0.0, 1.0 - distance / radius_cells);
      costs[x] = static_cast<std::int8_t>(1 + std::lround(98.0 * weight));
    }
  }
}
}  // namespace

std::vector<std::int8_t> make_costmap_data(
  const std::vector<std::int8_t> & occupancy, const std::uint32_t width, const std::uint32_t height,
  const float resolution, const std::int64_t obstacle_threshold, const double inflation_radius)
{
  if (width == 0 || height == 0 || static_cast<std::uint64_t>(width) * height != occupancy.size()) {
    throw std::invalid_argument("Map dimensions must be positive and match the occupancy data");
  }
  if (!std::isfinite(resolution) || resolution <= 0.0F) {
    throw std::invalid_argument("Map resolution must be finite and positive");
  }
  if (obstacle_threshold < 1 || obstacle_threshold > kOccupied) {
    throw std::invalid_argument("obstacle_threshold must be in [1, 100]");
  }
  if (!std::isfinite(inflation_radius) || inflation_radius < 0.0) {
    throw std::invalid_argument("inflation_radius must be finite and nonnegative");
  }

  std::vector<std::int8_t> costs(occupancy.size());
  const auto classify = [obstacle_threshold](std::int8_t cell) {
    if (cell < kUnknown || cell > kOccupied) {
      throw std::invalid_argument("Map occupancy must be -1 or in [0, 100]");
    }
    if (cell == kUnknown) {
      return kUnknown;
    }
    return cell >= obstacle_threshold ? kOccupied : kFree;
  };
  std::transform(occupancy.begin(), occupancy.end(), costs.begin(), classify);
  if (inflation_radius == 0.0 || std::find(costs.begin(), costs.end(), kOccupied) == costs.end()) {
    return costs;
  }

  const auto vertical = vertical_distances(costs, width);
  std::vector<ColumnSite> sites;
  sites.reserve(width);
  const double radius_cells = inflation_radius / resolution;
  for (std::size_t row = 0; row < costs.size(); row += width) {
    inflate_row(costs.data() + row, vertical.data() + row, width, radius_cells, sites);
  }
  return costs;
}
}  // namespace autoware::map_loader
