#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace four_ws
{
constexpr double pi = 3.14159265358979323846;
struct Wheel
{
  double angle{}, speed{};  // rad, rad/s
};
using Wheels = std::array<Wheel, 4>;  // FL FR RL RR
struct State
{
  double vx{}, vy{}, yaw{}, steering{};
};

struct Geometry
{
  double length, tread, radius, steer_limit, speed_limit;

  bool valid() const
  {
    for (double x : {length, tread, radius, steer_limit, speed_limit}) {
      if (!std::isfinite(x) || x <= 0) return false;
    }
    return steer_limit < pi / 2;
  }

  double x(unsigned i) const {return i < 2 ? length / 2 : -length / 2;}
  double y(unsigned i) const {return i % 2 ? -tread / 2 : tread / 2;}

  // With base_link at the axle midpoint the columns of the rigid-body
  // velocity matrix are orthogonal. Solve the normal equations directly.
  std::optional<State> feedback(const Wheels & wheels) const
  {
    State state{};
    double numerator = 0, denominator = 0;
    std::array<double, 4> u{}, v{};
    for (unsigned i = 0; i < 4; ++i) {
      const auto & w = wheels[i];
      if (!std::isfinite(w.angle) || !std::isfinite(w.speed) ||
          std::abs(w.angle) > pi / 2 + 0.02) return std::nullopt;
      const double c = std::cos(w.angle), s = std::sin(w.angle);
      u[i] = radius * w.speed * c;
      v[i] = radius * w.speed * s;
      state.vx += u[i] / 4;
      state.vy += v[i] / 4;
      state.yaw += (x(i) * v[i] - y(i) * u[i]) / (length * length + tread * tread);
      const double arm = x(i) * c + y(i) * s;
      numerator += arm * s;
      denominator += arm * arm;
    }
    for (unsigned i = 0; i < 4; ++i) {
      if (std::hypot(u[i] - state.vx + state.yaw * y(i),
          v[i] - state.vy - state.yaw * x(i)) > 0.25) return std::nullopt;
    }
    if (denominator > 0.05 * length * length) {
      state.steering = std::clamp(std::atan(length * numerator / denominator),
        -steer_limit, steer_limit);
    }
    return state;
  }

  std::optional<Wheels> targets(
    double vx, double steering, bool rotate, double yaw, bool crab, double vy,
    const Wheels & measured) const
  {
    for (double value : {vx, vy, steering, yaw}) {
      if (!std::isfinite(value)) return std::nullopt;
    }
    if (!crab && vy != 0) return std::nullopt;
    if (crab) {
      if (rotate || std::abs(vy) > 0.13 || std::abs(vx) > 0.05 || std::abs(yaw) > 0.09)
        return std::nullopt;
    } else if (rotate) {
      if (vx != 0 || std::abs(yaw) > 0.35) return std::nullopt;
    } else if (yaw != 0) {
      return std::nullopt;
    }
    Wheels result{};
    if ((rotate || crab) && vx == 0 && vy == 0 && yaw == 0) {
      for (unsigned i = 0; i < 4; ++i) result[i].angle = measured[i].angle;
      return result;
    }
    // Compute Ackermann directions using unit velocity, even at rest or reversing.
    double factor = 1;
    if (!rotate && !crab) {
      yaw = std::tan(std::clamp(steering, -steer_limit, steer_limit)) / length;
      factor = vx;
      vx = 1;
    }
    bool aligned = true;
    double peak = speed_limit;
    for (unsigned i = 0; i < 4; ++i) {
      const double u = vx - yaw * y(i), v = vy + yaw * x(i);
      const double magnitude = std::hypot(u, v);
      auto & w = result[i];
      if (magnitude >= 1e-10) {
        w = {std::atan2(v, u), magnitude * factor / radius};
        if (std::abs(w.angle) > pi / 2) {
          w.angle -= std::copysign(pi, w.angle);
          w.speed = -w.speed;
        }
      }
      peak = std::max(peak, std::abs(w.speed));
      aligned &= std::abs(w.angle - measured[i].angle) <= ((rotate || crab) ? 0.035 : 0.12);
    }
    for (auto & w : result) w.speed *= aligned ? speed_limit / peak : 0;
    return result;
  }
};
}  // namespace four_ws
