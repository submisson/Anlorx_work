// SPDX-License-Identifier: Apache-2.0
// Standalone test of the actual raster fusion core (no ROS dependencies).
// g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_costmap_fusion_core_standalone.cpp -o /tmp/fusion_core && /tmp/fusion_core
#include "autoware/freespace_planner/detail/costmap_fusion_core.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

using autoware::freespace_planner::detail::fuseProjectedCells;
using autoware::freespace_planner::detail::Point2D;
using Costs = std::vector<std::int8_t>;

void check(const char * name, Costs local, unsigned lw, unsigned lh, const Costs & global,
  unsigned gw, unsigned gh, Point2D base, double ratio, double yaw, bool outside,
  const Costs & expected, int threshold = 65)
{
  const auto c = std::cos(yaw) * ratio / 2;
  const auto s = std::sin(yaw) * ratio / 2;
  fuseProjectedCells(local, lw, lh, global, gw, gh, base, {c, s}, {-s, c}, ratio,
    threshold, outside);
  if (local != expected) {
    throw std::runtime_error(name);
  }
  std::cout << "PASS: " << name << '\n';
}

int main()
{
  const double pi = std::acos(-1.0);
  check("union, threshold and unknown", {100, 0, 0, -1, 42}, 5, 1, {0, 65, -1, 0, 64},
    5, 1, {0, 0}, 1, 0, true, {100, 100, 100, -1, 42});
  check("fine obstacle in coarse cell", {0, 0}, 2, 1, {100, 0, 0, 0, 0, 0, 0, 0},
    4, 2, {0, 0}, 2, 0, true, {100, 0});
  check("translated grid", {0, 0}, 2, 1, {0, 0, 100, 0}, 4, 1, {1, 0}, 1, 0, true, {0, 100});
  check("90 degree grid", {0, 0}, 2, 1, {0, 0, 0, 0, 100, 0, 0, 0, 0}, 3, 3,
    {2, 0}, 1, pi / 2, true, {0, 100});
  Costs corner(16, 0);
  corner[0] = 100;
  check("45 degree false AABB corner", {0}, 1, 1, corner, 4, 4, {1.5, 0.9}, 1, pi / 4, true, {0});
  corner[5] = 100;
  check("45 degree true overlap", {0}, 1, 1, corner, 4, 4, {1.5, 0.9}, 1, pi / 4, true, {100});
  check("outside blocked", {0, 0}, 2, 1, {0}, 1, 1, {0, 0}, 1, 0, true, {0, 100});
  check("outside local only", {0, 0}, 2, 1, {0}, 1, 1, {0, 0}, 1, 0, false, {0, 0});
  check("partial coverage preserves global obstacle", {0, 0}, 2, 1, {100}, 1, 1,
    {-0.5, 0}, 1, 0, false, {100, 100});
  check("independent global threshold", {0, 0}, 2, 1, {99, 100}, 2, 1,
    {0, 0}, 1, 0, true, {0, 100}, 100);
  check("fine local cells", {0, 0, 0, 0}, 4, 1, {0, 100}, 2, 1,
    {0, 0}, 0.5, 0, true, {0, 0, 100, 100});
}
