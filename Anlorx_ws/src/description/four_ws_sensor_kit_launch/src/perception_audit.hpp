#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_set>

namespace mid360 {
// The monitored ROS 2 messages all start with std_msgs/Header. Read only
// header.stamp from a plain CDR1 stream, without unpacking point arrays.
inline std::optional<int64_t> header_stamp(const uint8_t *data, size_t size) {
  if (!data || size<12 || data[0]!=0 || data[1]>1) return {};
  const auto word=[&](size_t pos) {
    uint32_t n=0;
    for(size_t j=0;j<4;++j) n=(n<<8)|data[pos+(data[1]?3-j:j)];
    return n;
  };
  const auto sec=word(4), ns=word(8);
  if (sec>INT32_MAX || ns>=1000000000U || (!sec && !ns)) return {};
  return int64_t(sec)*1000000000LL+ns;
}

struct PerceptionStats {
  static constexpr int64_t period=100000000;
  std::unordered_set<int64_t> stamps;
  unsigned duplicates=0, reordered=0, invalid=0, late=0;
  int64_t max_age=0, max_gap=0, last_rx=0, last_stamp=0;

  void observe(std::optional<int64_t> stamp, int64_t now, int64_t rx,
               int64_t first, int64_t end, bool aligned) {
    if (!stamp) { if (now>=first && now<end) ++invalid; return; }
    if (*stamp<first || *stamp>=end) return;
    if (aligned && (*stamp-first)%period) { ++invalid; return; }
    if (!stamps.insert(*stamp).second) { ++duplicates; return; }
    const auto age=now-*stamp;
    if (age<(aligned?period:0) || age>=2*period) ++late;
    if (last_stamp) {
      if (*stamp<last_stamp) ++reordered;
      max_gap=std::max(max_gap,rx-last_rx);
    }
    max_age=std::max(max_age,age);
    last_rx=rx;
    last_stamp=*stamp;
  }
  bool passed(size_t expected, bool aligned) const {
    // Allow one boundary sample on either side for the independent tracker clock.
    const auto margin=aligned?0U:1U;
    return !stamps.empty() && stamps.size()+margin>=expected &&
      stamps.size()<=expected+margin && !duplicates && !reordered && !invalid && !late &&
      max_gap<2*period;
  }
};
}  // namespace mid360
