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
#include "lanelet_mask.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
using namespace autoware::map_loader;
using Cells = std::vector<std::int8_t>;

TEST(LaneletMask, ClipsAndUnionsPolygons)
{
  const GridGeometry g{5, 3, 1.0, 0.0, 0.0, 0.0};
  const Polygon2d road{{-2, 0}, {3, 0}, {3, 2}, {-2, 2}};
  const Polygon2d parking{{2, 1}, {7, 1}, {7, 3}, {2, 3}};
  const DrivableMask expected{1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 0, 0, 1, 1, 1};
  EXPECT_EQ(rasterize_drivable_area(g, {road, parking}), expected);
  EXPECT_EQ(rasterize_drivable_area(g, {parking, road, road}), expected);
  EXPECT_EQ(rasterize_drivable_area(g, {}), DrivableMask(15, 0));
}

TEST(LaneletMask, HandlesRotatedOriginAndLargeCoordinates)
{
  const GridGeometry g{4, 3, 0.25, 89747.0, 43100.0, 0.35};
  Polygon2d world;
  for (const auto & p : Polygon2d{{1, 0}, {3, 0}, {3, 2}, {1, 2}}) {
    world.push_back({
      g.origin_x + g.resolution * (std::cos(g.origin_yaw) * p.x - std::sin(g.origin_yaw) * p.y),
      g.origin_y + g.resolution * (std::sin(g.origin_yaw) * p.x + std::cos(g.origin_yaw) * p.y)});
  }
  EXPECT_EQ(rasterize_drivable_area(g, {world}), (DrivableMask{0, 1, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0}));
}

TEST(LaneletMask, HandlesConcavePolygonsAndWinding)
{
  const GridGeometry g{3, 3, 1.0, 0.0, 0.0, 0.0};
  Polygon2d polygon{{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 3}, {0, 3}};
  const DrivableMask expected{1, 1, 1, 1, 0, 0, 1, 0, 0};
  EXPECT_EQ(rasterize_drivable_area(g, {polygon}), expected);
  std::reverse(polygon.begin(), polygon.end());
  EXPECT_EQ(rasterize_drivable_area(g, {polygon}), expected);
}

TEST(LaneletMask, SharedEdgesDoNotCreateGaps)
{
  const GridGeometry g{3, 1, 1.0, 0.0, 0.0, 0.0};
  const Polygon2d a{{0, 0}, {1.5, 0}, {1.5, 1}, {0, 1}};
  const Polygon2d b{{1.5, 0}, {3, 0}, {3, 1}, {1.5, 1}};
  EXPECT_EQ(rasterize_drivable_area(g, {a, b}), (DrivableMask{1, 1, 1}));
}

TEST(LaneletMask, KeepsObstaclesAndUnknownsInside)
{
  const Cells base{0, 100, -1, 34, -1, 0};
  EXPECT_EQ(apply_drivable_mask(base, {1, 1, 1, 1, 0, 0}), (Cells{0, 100, -1, 34, 100, 100}));
  // A later map update must be computed from base, not from the previous masked output.
  EXPECT_EQ(apply_drivable_mask(base, {0, 0, 0, 0, 1, 1}), (Cells{100, 100, 100, 100, -1, 0}));
}

TEST(LaneletMask, OptionalBoundaryInflation)
{
  const Cells occupancy{0, 0, 0, 0, 0};
  const DrivableMask mask{0, 1, 1, 1, 1};
  const auto base = make_costmap_data(occupancy, 5, 1, 1.0F, 65, 2.0);
  EXPECT_EQ(apply_drivable_mask(base, mask), (Cells{100, 0, 0, 0, 0}));
  EXPECT_EQ(
    make_costmap_data(apply_drivable_mask(occupancy, mask), 5, 1, 1.0F, 65, 2.0),
    (Cells{100, 50, 1, 0, 0}));
}

TEST(LaneletMask, InvalidInputs)
{
  EXPECT_THROW(rasterize_drivable_area({0, 1, 1, 0, 0, 0}, {}), std::invalid_argument);
  EXPECT_THROW(rasterize_drivable_area({1, 1, 0, 0, 0, 0}, {}), std::invalid_argument);
  const GridGeometry g{1, 1, 1, 0, 0, 0};
  EXPECT_THROW(rasterize_drivable_area(g, {{{0, 0}, {1, 1}}}), std::invalid_argument);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(rasterize_drivable_area(g, {{{0, 0}, {1, 0}, {nan, 1}}}), std::invalid_argument);
  EXPECT_THROW(apply_drivable_mask({0, 0}, {1}), std::invalid_argument);
}
}  // namespace
