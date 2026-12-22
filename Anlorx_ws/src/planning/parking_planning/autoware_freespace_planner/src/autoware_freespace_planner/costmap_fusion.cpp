// SPDX-License-Identifier: Apache-2.0
#include "autoware/freespace_planner/costmap_fusion.hpp"

#include "autoware/freespace_planner/detail/costmap_fusion_core.hpp"

#include <tf2/LinearMath/Transform.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace autoware::freespace_planner
{
namespace
{
constexpr double kEpsilon = 1e-9;
constexpr double kPlanarTolerance = 1e-6;

// Accept yaw and translation, but reject roll/pitch rather than projecting a tilted grid.
tf2::Transform checkedTransform(
  double x, double y, double z, const geometry_msgs::msg::Quaternion & rotation)
{
  tf2::Quaternion q(rotation.x, rotation.y, rotation.z, rotation.w);
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
    !std::isfinite(q.length2()) || q.length2() < kEpsilon) {
    throw std::invalid_argument("Non-finite or invalid costmap transform");
  }
  q.normalize();
  const tf2::Matrix3x3 basis(q);
  if (std::abs(basis[2][0]) > kPlanarTolerance ||
    std::abs(basis[2][1]) > kPlanarTolerance || basis[2][2] < 1.0 - kPlanarTolerance) {
    throw std::invalid_argument("Costmap transform must be planar (yaw only)");
  }
  return tf2::Transform(q, tf2::Vector3(x, y, z));
}

tf2::Transform gridOrigin(const nav_msgs::msg::OccupancyGrid & grid)
{
  const auto & p = grid.info.origin.position;
  return checkedTransform(p.x, p.y, p.z, grid.info.origin.orientation);
}
}  // namespace

void validateCostmap(const nav_msgs::msg::OccupancyGrid & grid)
{
  if (grid.header.frame_id.empty() || grid.info.width == 0 || grid.info.height == 0 ||
    !std::isfinite(grid.info.resolution) || grid.info.resolution <= 0.0 ||
    static_cast<std::uint64_t>(grid.info.width) * grid.info.height != grid.data.size() ||
    grid.data.size() > static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max())) {
    throw std::invalid_argument("Invalid costmap frame, resolution, dimensions or data size");
  }
  (void)gridOrigin(grid);
}

nav_msgs::msg::OccupancyGrid fuseCostmaps(
  const nav_msgs::msg::OccupancyGrid & local, const nav_msgs::msg::OccupancyGrid & global,
  const geometry_msgs::msg::Transform & global_from_local, const int global_obstacle_threshold,
  const bool outside_global_costmap_is_obstacle)
{
  validateCostmap(local);
  validateCostmap(global);
  if (global_obstacle_threshold < 1 || global_obstacle_threshold > 100) {
    throw std::invalid_argument("Global obstacle threshold must be in [1, 100]");
  }
  const auto & t = global_from_local.translation;
  const auto transform = gridOrigin(global).inverse() *
    checkedTransform(t.x, t.y, t.z, global_from_local.rotation) * gridOrigin(local);
  const double gr = global.info.resolution;
  const double ratio = local.info.resolution / gr;
  // Local cell center and its two half-edges in global grid index coordinates.
  const auto base = transform.getOrigin() / gr;
  const auto u = transform.getBasis().getColumn(0) * (ratio / 2.0);
  const auto v = transform.getBasis().getColumn(1) * (ratio / 2.0);
  auto fused = local;
  detail::fuseProjectedCells(
    fused.data, local.info.width, local.info.height, global.data, global.info.width,
    global.info.height, {base.x(), base.y()}, {u.x(), u.y()}, {v.x(), v.y()}, ratio,
    global_obstacle_threshold, outside_global_costmap_is_obstacle);
  return fused;
}
}  // namespace autoware::freespace_planner
