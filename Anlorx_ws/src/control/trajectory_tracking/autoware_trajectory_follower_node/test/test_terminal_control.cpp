// Copyright 2026 Anlorx
// SPDX-License-Identifier: Apache-2.0
#include "autoware/trajectory_follower_node/terminal_control.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace autoware::motion::control::trajectory_follower_node
{
TEST(TerminalControl, RadialToleranceDwellAndReset)
{
  TerminalControl controller;
  auto step = [&](double time, double x, double y, double speed, double yaw, double limit) {
    return controller.step(time, x, y, yaw, speed, 0., 0.03, 0.034906585, 1.2165, 0.7, limit);
  };
  EXPECT_GT(step(0., 0.025, 0.025, 0., 2., 0.1).velocity, 0.);
  EXPECT_EQ(step(0.1, 0.04, 0., 0., 2., 0.).velocity, 0.);
  EXPECT_FALSE(step(0.2, 0.03, 0., 0.02, 2., 0.).rotating);
  for (int i = 3; i < 6; ++i) {
    EXPECT_FALSE(step(0.1 * i, 0.03, 0., 0., 2., 0.).rotating);
  }
  const auto spin = step(0.6, 0.03, 0., 0., 2., 0.);
  EXPECT_TRUE(spin.rotating);
  EXPECT_DOUBLE_EQ(spin.velocity, 0.);
  EXPECT_DOUBLE_EQ(spin.yaw_rate, 0.3);
  EXPECT_LT(step(0.7, 0.02, 0., 0., -0.07, 0.).yaw_rate, 0.);
  EXPECT_EQ(step(0.8, 0.02, 0., 0., 0.03, 0.).yaw_rate, 0.);
  const auto drift = step(0.9, 0.04, 0., 0., 2., 0.1);
  EXPECT_EQ(drift.velocity, 0.);
  EXPECT_EQ(drift.yaw_rate, 0.);
  controller.reset();
  EXPECT_GT(step(1., 0.04, 0., 0., 2., 0.1).velocity, 0.);
}

TEST(TerminalControl, RespectRemainingStops)
{
  struct Position { double x, y; };
  struct Point {
    struct { Position position; } pose;
    float longitudinal_velocity_mps;
  };
  const Position ego{0., 0.}, goal{0.6, 0.};
  std::vector<Point> path{
    {{{-1., 0.}}, 0.F}, {{ego}, 0.2F}, {{{0.4, 0.}}, 0.1F}, {{goal}, 0.F}};
  auto limit = [&]() { return approachSpeedLimit(path, ego, goal, 0.03); };
  ASSERT_TRUE(limit().has_value());
  EXPECT_NEAR(*limit(), 0.1, 1.e-6);
  path[2].longitudinal_velocity_mps = 0.F;
  EXPECT_FALSE(limit());
  path[2].longitudinal_velocity_mps = -0.1F;
  EXPECT_FALSE(limit());
  path[2].longitudinal_velocity_mps = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(limit());
  path[2].longitudinal_velocity_mps = 0.F;
  path[1].longitudinal_velocity_mps = 0.F;
  EXPECT_FALSE(limit());
  const auto at_goal = approachSpeedLimit(path, goal, goal, 0.03);
  ASSERT_TRUE(at_goal.has_value());
  EXPECT_DOUBLE_EQ(*at_goal, 0.);
  path[1].longitudinal_velocity_mps = 0.2F;
  path[2].longitudinal_velocity_mps = 0.1F;
  path.push_back(path.back());
  ASSERT_TRUE(limit().has_value());
  path.insert(path.end() - 1, {{ego}, 0.1F});
  EXPECT_FALSE(limit());
  EXPECT_FALSE(approachSpeedLimit(path, goal, goal, 0.03));
  path.erase(path.end() - 2);
  path.back().pose.position.x += 0.031;
  EXPECT_FALSE(limit());
}

TEST(TerminalControl, HalfTurnAndInvalidInputs)
{
  struct Quaternion { double x, y, z, w; };
  EXPECT_TRUE(validOrientation(Quaternion{0., 0., 1., 0.}));
  EXPECT_FALSE(validOrientation(Quaternion{0., 0., 0., 0.}));
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validOrientation(Quaternion{0., 0., nan, 1.}));
  for (double sign : {-1., 1.}) {
    TerminalControl controller;
    auto sample = [&](double t, double error) {
      return controller.step(t, 0., 0., error, 0., 0., 0.03, 0.035, 1.2165, 0.7, 0.);
    };
    const auto pi = std::acos(-1.);
    EXPECT_FALSE(sample(0., sign * pi).rotating);
    EXPECT_FALSE(sample(0.14, sign * pi).rotating);
    EXPECT_DOUBLE_EQ(sample(0.28, sign * pi).yaw_rate, sign * 0.3);
    EXPECT_DOUBLE_EQ(sample(0.32, sign * (pi + 0.01)).yaw_rate, -sign * 0.3);
    EXPECT_FALSE(sample(0.36, nan).rotating);
    EXPECT_FALSE(sample(0.4, sign * pi).rotating);
  }
}

TEST(TerminalControl, ShortestTurnRequiresContinuousStandstill)
{
  TerminalControl control;
  auto step = [&](double now, double omega) {
    return control.step(now, 0., 0., -6.2, 0., omega, 0.03, 0.035, 1.2165, 0.7, 0.);
  };
  EXPECT_FALSE(step(0., 0.).rotating);
  EXPECT_FALSE(step(0.15, 0.02).rotating);
  EXPECT_FALSE(step(0.30, 0.).rotating);
  EXPECT_FALSE(step(0.45, 0.).rotating);
  const auto turn = step(0.60, 0.);
  EXPECT_GT(turn.yaw_rate, 0.);
  EXPECT_LT(turn.yaw_rate, 0.11);
  control.interrupt();
  EXPECT_FALSE(step(0.65, 0.1).rotating);
  EXPECT_FALSE(step(0.70, 0.).rotating);
  EXPECT_FALSE(step(1.00, 0.).rotating);
  EXPECT_FALSE(step(0.1, 0.).rotating);
  EXPECT_FALSE(step(0.2, 0.).rotating);
}

TEST(TerminalControl, StandstillTimerStartsAtZeroAndRestartsAfterInterrupt)
{
  TerminalControl controller;
  auto step = [&](double now) {
    return controller.step(now, 0., 0., 1., 0., 0., 0.03, 0.035, 1.2165, 0.7, 0.);
  };
  EXPECT_FALSE(step(0.).rotating);
  EXPECT_FALSE(step(0.125).rotating);
  EXPECT_FALSE(step(0.249).rotating);
  EXPECT_TRUE(step(0.25).rotating);
  controller.interrupt();
  EXPECT_FALSE(step(0.375).rotating);
  EXPECT_FALSE(step(0.5).rotating);
  EXPECT_TRUE(step(0.625).rotating);
}

TEST(TerminalControl, KinematicApproachAndRotation)
{
  TerminalControl controller;
  double x = 0., y = 0., yaw = 0., v = 0., omega = 0.;
  for (int i = 0; i < 1200; ++i) {
    const double dx = 0.7 - x;
    const double dy = 0.05 - y;
    const auto cmd = controller.step(
      i * 0.03, dx * std::cos(yaw) + dy * std::sin(yaw),
      dy * std::cos(yaw) - dx * std::sin(yaw), 2.8 - yaw, v, omega,
      0.03, 0.034906585, 1.2165, 0.7, 0.2);
    if (cmd.rotating) {
      EXPECT_LE(std::hypot(dx, dy), 0.03);
    }
    v = cmd.velocity;
    omega = cmd.rotating ? cmd.yaw_rate : v * std::tan(cmd.steering) / 1.2165;
    x += 0.03 * v * std::cos(yaw);
    y += 0.03 * v * std::sin(yaw);
    yaw += 0.03 * omega;
  }
  EXPECT_LE(std::hypot(0.7 - x, 0.05 - y), 0.03);
  EXPECT_LE(std::abs(2.8 - yaw), 0.034906585);
  EXPECT_EQ(v, 0.);
  EXPECT_EQ(omega, 0.);
}
}  // namespace autoware::motion::control::trajectory_follower_node
