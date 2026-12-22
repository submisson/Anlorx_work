// SPDX-License-Identifier: Apache-2.0
#include "autoware/freespace_planner/costmap_fusion.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
#include <cstddef>

namespace autoware::freespace_planner
{
namespace
{
nav_msgs::msg::OccupancyGrid grid(std::uint32_t w, std::uint32_t h, float resolution = 1.0F)
{
  nav_msgs::msg::OccupancyGrid result;
  result.header.frame_id = "map";
  result.info.width = w;
  result.info.height = h;
  result.info.resolution = resolution;
  result.info.origin.orientation.w = 1.0;
  result.data.resize(static_cast<std::size_t>(w) * h, 0);
  return result;
}
geometry_msgs::msg::Transform identity()
{
  geometry_msgs::msg::Transform result;
  result.rotation.w = 1.0;
  return result;
}
}  // namespace

TEST(CostmapFusion, ObstacleUnionAndUnknown)
{
  auto local = grid(5, 1);
  auto global = grid(5, 1);
  local.data = {100, 0, 0, -1, 42};
  global.data = {0, 65, -1, 0, 64};
  const auto fused = fuseCostmaps(local, global, identity(), 65, true);
  EXPECT_EQ(fused.data, (std::vector<std::int8_t>{100, 100, 100, -1, 42}));
  EXPECT_EQ(fused.info, local.info);
  EXPECT_EQ(fused.header, local.header);
  EXPECT_EQ(local.data[1], 0);
}

TEST(CostmapFusion, CoarseLocalCellKeepsFineGlobalObstacle)
{
  auto local = grid(2, 1, 2.0F);
  auto global = grid(4, 2);
  global.data[0] = 100;  // not at the center of the coarse cell
  EXPECT_EQ(fuseCostmaps(local, global, identity(), 100, true).data,
    (std::vector<std::int8_t>{100, 0}));
}

TEST(CostmapFusion, OriginAndFrameTranslation)
{
  auto local = grid(2, 1);
  auto global = grid(4, 1);
  local.header.frame_id = "odom";
  local.info.origin.position.x = 10.0;
  global.info.origin.position.x = 5.0;
  global.data[2] = 100;
  auto tf = identity();
  tf.translation.x = -4.0;
  EXPECT_EQ(fuseCostmaps(local, global, tf, 65, true).data,
    (std::vector<std::int8_t>{0, 100}));
}

TEST(CostmapFusion, RotatedOrigin)
{
  auto local = grid(2, 1);
  auto global = grid(3, 3);
  local.info.origin.position.x = 2.0;
  local.info.origin.orientation.z = std::sqrt(0.5);
  local.info.origin.orientation.w = std::sqrt(0.5);
  global.data[4] = 100;
  EXPECT_EQ(fuseCostmaps(local, global, identity(), 65, true).data,
    (std::vector<std::int8_t>{0, 100}));
}

TEST(CostmapFusion, RotatedCellDoesNotIncludeBoundingBoxCorner)
{
  auto local = grid(1, 1);
  auto global = grid(4, 4);
  const double angle = std::acos(-1.0) / 8.0;
  local.info.origin.orientation.z = std::sin(angle);
  local.info.origin.orientation.w = std::cos(angle);
  // Use a shifted diamond whose upper-left bounding-box corner is disjoint.
  local.info.origin.position.x = 1.5;
  local.info.origin.position.y = 0.9;
  global.data[0] = 100;
  EXPECT_EQ(fuseCostmaps(local, global, identity(), 65, true).data[0], 0);
}

TEST(CostmapFusion, OutsideCoveragePolicy)
{
  auto local = grid(2, 1);
  auto global = grid(1, 1);
  EXPECT_EQ(fuseCostmaps(local, global, identity(), 65, true).data,
    (std::vector<std::int8_t>{0, 100}));
  EXPECT_EQ(fuseCostmaps(local, global, identity(), 65, false).data, local.data);
  local.info.origin.position.x = -0.5;
  global.data[0] = 100;
  EXPECT_EQ(fuseCostmaps(local, global, identity(), 65, false).data,
    (std::vector<std::int8_t>{100, 100}));
}

TEST(CostmapFusion, RejectMalformedGridAndTransform)
{
  auto local = grid(2, 1);
  auto global = grid(2, 1);
  global.data.pop_back();
  EXPECT_THROW(fuseCostmaps(local, global, identity(), 65, true), std::invalid_argument);
  global = grid(2, 1);
  EXPECT_THROW(fuseCostmaps(local, global, identity(), 0, true), std::invalid_argument);
  auto tf = identity();
  tf.rotation.w = 0;
  EXPECT_THROW(fuseCostmaps(local, global, tf, 65, true), std::invalid_argument);
}
}  // namespace autoware::freespace_planner
