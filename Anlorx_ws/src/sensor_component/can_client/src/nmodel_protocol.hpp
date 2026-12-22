#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace nmodel
{
constexpr uint32_t command_id = 0x29A;
constexpr uint32_t counter_id = 0x29C;
constexpr uint32_t feedback_id = 0x224;
constexpr double degree = 3.14159265358979323846 / 180.0;
using Bytes = std::array<uint8_t, 8>;

struct Wheel
{
  double angle{};  // rad
  double speed{};  // rad/s at wheel
};
using Wheels = std::array<Wheel, 4>;  // FL, FR, RL, RR
// nmodel.cpp uses LF, LB, RF, RB on both directions of the bus.
constexpr std::array<unsigned, 4> wire_order{0, 2, 1, 3};

inline std::optional<Wheels> decode(const Bytes & data, double radius)
{
  if (!std::isfinite(radius) || radius <= 0) return std::nullopt;
  Wheels wheels{};
  for (unsigned i = 0; i < 4; ++i) {
    if (data[4 + i] > 180) return std::nullopt;
    wheels[wire_order[i]] = {(data[4 + i] - 90) * degree, (data[i] - 100) * 0.01 / radius};
  }
  return wheels;
}

inline Bytes hold(const Wheels & measured)
{
  Bytes data{};
  for (unsigned i = 0; i < 4; ++i) {
    data[i] = static_cast<uint8_t>(std::lround(measured[wire_order[i]].angle / degree + 90));
    data[i + 4] = 100;
  }
  return data;
}

inline Bytes encode(const Wheels & target, const Wheels & measured, double radius)
{
  auto data = hold(measured);
  if (!std::isfinite(radius) || radius <= 0) return data;
  bool aligned = true;
  for (unsigned i = 0; i < 4; ++i) {
    const auto & w = target[wire_order[i]];
    if (!std::isfinite(w.angle) || !std::isfinite(w.speed) ||
        std::abs(w.angle) > 90 * degree + 1e-6) return hold(measured);
    data[i] = static_cast<uint8_t>(std::lround(w.angle / degree + 90));
    aligned &= std::abs(w.angle - measured[wire_order[i]].angle) <= 50 * degree;
  }
  if (aligned) {
    for (unsigned i = 0; i < 4; ++i) {
      const double mps = target[wire_order[i]].speed * radius;
      data[i + 4] = static_cast<uint8_t>(std::lround(std::clamp((mps + 1) * 100, 0., 255.)));
    }
  }
  return data;
}

inline Bytes counter_frame(Bytes command, uint8_t & counter)
{
  command[0] = ++counter;
  return command;
}
}  // namespace nmodel
