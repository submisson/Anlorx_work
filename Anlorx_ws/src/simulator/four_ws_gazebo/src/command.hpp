#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>

namespace four_ws {
using Nanoseconds = std::int64_t;
constexpr Nanoseconds ms = 1000000;
constexpr double max_angle = 1.5707963267948966;
constexpr double max_speed = 1.5 / 0.175;
struct Wheel { double angle{}, speed{}; };
struct Target {
  Nanoseconds stamp{}, start{}, end{};
  std::array<Wheel, 4> wheels{};
};
class CommandWindow {
public:
  const char * rejection_reason() const { return rejection_; }
  Nanoseconds last_stamp() const { return last_stamp_; }
  bool accept(Target cmd, Nanoseconds now) {
    rejection_ = "none";
    // Identical transport retransmissions are idempotent: they never renew
    // the deadline, change the active target or resurrect a stopped target.
    if (last_raw_ && cmd.stamp == last_stamp_) {
      if (same(cmd, *last_raw_)) return true;
      return reject("conflicting same-stamp command");
    }
    if (cmd.stamp <= last_stamp_) return reject("out-of-order stamp");
    const Target raw = cmd;
    if (cmd.start == 0) cmd.start = now;
    if (cmd.stamp > now + 50*ms) return reject("future stamp");
    if (now - cmd.stamp > 300*ms) return reject("stale stamp");
    if (cmd.start > now + 100*ms) return reject("future control_time");
    if (cmd.end <= std::max({now, cmd.start, cmd.stamp})) return reject("expired valid_until");
    if (cmd.end - cmd.stamp > 500*ms) return reject("validity interval too long");
    for (auto & w : cmd.wheels) {
      if (!std::isfinite(w.angle) || !std::isfinite(w.speed)) return reject("nonfinite wheel target");
      if (std::abs(w.angle) > max_angle + 1e-6 || std::abs(w.speed) > max_speed + 1e-5)
        return reject("wheel target out of range");
      w.angle = std::clamp(w.angle, -max_angle, max_angle);
      w.speed = std::clamp(w.speed, -max_speed, max_speed);
    }
    last_stamp_ = cmd.stamp;
    last_raw_ = raw;
    cmd.end = std::min(cmd.end, now + 300*ms);
    // An earlier-arriving command may still be due before this scheduled target.
    while (!pending_.empty() && pending_.back().start >= cmd.start) pending_.pop_back();
    pending_.push_back(cmd);
    return true;
  }
  const Target * at(Nanoseconds now) {
    while (!pending_.empty() && pending_.front().start <= now) {
      active_ = pending_.front();
      pending_.pop_front();
    }
    if (active_ && active_->end <= now) active_.reset();
    return active_ ? &*active_ : nullptr;
  }
  void stop() { active_.reset(); pending_.clear(); }
private:
  static bool same(const Target & a, const Target & b) {
    if (a.stamp != b.stamp || a.start != b.start || a.end != b.end) return false;
    for (std::size_t i=0; i<a.wheels.size(); ++i) {
      if (a.wheels[i].angle != b.wheels[i].angle || a.wheels[i].speed != b.wheels[i].speed)
        return false;
    }
    return true;
  }
  bool reject(const char * reason) { rejection_ = reason; stop(); return false; }
  const char * rejection_{"none"};
  Nanoseconds last_stamp_{0};
  std::deque<Target> pending_;
  std::optional<Target> active_, last_raw_;
};
}  // namespace four_ws
