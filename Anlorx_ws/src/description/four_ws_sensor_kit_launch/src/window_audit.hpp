#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace mid360 {
class WindowAudit {
 public:
  static constexpr int64_t period = 100000000;
  static constexpr unsigned streams = 6;
  struct Stats {
    unsigned unique=0, duplicates=0, reordered=0, off_grid=0, late=0, empty=0;
    int64_t max_age=0, max_gap=0, previous_rx=0, previous_stamp=0;
  };

  WindowAudit(int64_t first_stamp, unsigned windows)
      : first_(first_stamp), seen_(windows,0) {}

  void observe(unsigned index, int64_t stamp, int64_t now, int64_t rx, bool empty) {
    const auto offset=stamp-first_;
    if (offset<0 || offset>=int64_t(seen_.size())*period) return;
    auto& s=stats_.at(index);
    if (offset%period!=0) {
      ++s.off_grid;
      return;
    }
    auto& mask=seen_.at(static_cast<size_t>(offset/period));
    const auto bit=1U<<index;
    if (mask&bit) {
      ++s.duplicates;
      return;
    }
    mask|=bit;
    if (s.unique) {
      if (stamp<s.previous_stamp) ++s.reordered;
      s.max_gap=std::max(s.max_gap,rx-s.previous_rx);
    }
    ++s.unique;
    s.previous_stamp=stamp;
    s.previous_rx=rx;
    const auto age=now-stamp;
    s.max_age=std::max(s.max_age,age);
    if (age<period || age>=2*period) ++s.late;
    if (empty) ++s.empty;
  }

  const Stats& stats(unsigned i) const {return stats_.at(i);}
  size_t complete() const {
    return std::count(seen_.begin(),seen_.end(),(1U<<streams)-1);
  }
  bool passed() const {
    if (complete()!=seen_.size()) return false;
    for (const auto& s:stats_)
      if (s.duplicates || s.reordered || s.off_grid || s.late || s.empty) return false;
    return true;
  }

 private:
  int64_t first_;
  std::vector<uint8_t> seen_;
  std::array<Stats,streams> stats_{};
};
}  // namespace mid360
