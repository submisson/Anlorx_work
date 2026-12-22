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

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
using autoware::map_loader::make_costmap_data;
using Cells = std::vector<std::int8_t>;

TEST(GridCostmap, ZeroRadiusStillClassifiesScaledOccupancies)
{
  EXPECT_EQ(
    make_costmap_data({-1, 0, 64, 65, 99}, 5, 1, 0.5F, 65, 0.0), (Cells{-1, 0, 0, 100, 100}));
}

TEST(GridCostmap, NoObstaclesLeaveKnownSpaceClear)
{
  EXPECT_EQ(make_costmap_data({-1, 0, 20, -1}, 2, 2, 0.5F, 65, 2.0), (Cells{-1, 0, 0, -1}));
}

TEST(GridCostmap, IncludesBoundaryAtDecimalResolution)
{
  const Cells input{0, 0, 0, 0, 100, -1};
  const Cells expected{0, 1, 34, 66, 100, -1};
  EXPECT_EQ(make_costmap_data(input, 1, 6, 0.05F, 65, 0.15), expected);
  EXPECT_EQ(make_costmap_data(input, 6, 1, 0.05F, 65, 0.15), expected);
}

TEST(GridCostmap, CombinesMultipleObstaclesByEuclideanDistance)
{
  const Cells input{
    100, 0, 0, 0,   0,
      0, 0, 0, 0,   0,
      0, 0, 0, 0, 100};
  const Cells expected{
    100, 50, 1,  0,   1,
     50, 30, 0, 30,  50,
      1,  0, 1, 50, 100};
  EXPECT_EQ(make_costmap_data(input, 5, 3, 1.0F, 65, 2.0), expected);
}

TEST(GridCostmap, RejectsInvalidGeometryAndParameters)
{
  EXPECT_THROW(make_costmap_data({}, 0, 1, 1.0F, 65, 0.6), std::invalid_argument);
  EXPECT_THROW(make_costmap_data({0}, 2, 1, 1.0F, 65, 0.6), std::invalid_argument);
  EXPECT_THROW(make_costmap_data({0}, 1, 1, 0.0F, 65, 0.6), std::invalid_argument);
  EXPECT_THROW(make_costmap_data({0}, 1, 1, 1.0F, 0, 0.6), std::invalid_argument);
  EXPECT_THROW(make_costmap_data({0}, 1, 1, 1.0F, 101, 0.6), std::invalid_argument);
  EXPECT_THROW(make_costmap_data({0}, 1, 1, 1.0F, 65, -0.1), std::invalid_argument);
  EXPECT_THROW(
    make_costmap_data({0}, 1, 1, 1.0F, 65, std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
}
}  // namespace
