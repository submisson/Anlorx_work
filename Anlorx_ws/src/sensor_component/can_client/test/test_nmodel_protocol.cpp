#include "../src/nmodel_protocol.hpp"
#include <limits>

int main()
{
  using namespace nmodel;
  const Bytes data{110, 70, 120, 60, 100, 60, 110, 50};
  const auto w = decode(data, 0.1);
  if (!w || std::abs((*w)[1].speed - 2) > 1e-6 || std::abs((*w)[2].angle + 30*degree) > 1e-6)
    return 1;
  const Bytes cmd{100,60,110,50,110,70,120,60};
  if (encode(*w, *w, 0.1) != cmd) return 2;
  uint8_t counter = 255;
  auto next = counter_frame(cmd, counter);
  if (next[0] != 0 || next[1] != 60 || next[7] != 60 || counter_frame(cmd, counter)[0] != 1)
    return 3;
  auto target = *w;
  target[0].angle = -60 * degree;
  if (encode(target, *w, 0.1) != Bytes{30,60,110,50,100,100,100,100}) return 4;
  target[0].angle = std::numeric_limits<double>::quiet_NaN();
  if (encode(target, *w, 0.1) != hold(*w)) return 5;
  if (decode({0,0,0,0,181,0,0,0}, 0.1) || decode(data, 0)) return 6;
  return 0;
}
