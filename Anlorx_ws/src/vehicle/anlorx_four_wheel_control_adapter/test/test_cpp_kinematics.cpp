#include "../src/kinematics.hpp"

int main()
{
  using namespace four_ws;
  Geometry g{1.2165, 0.68, 0.175, 0.7, 8.571428};
  if (!g.valid()) return 1;
  for (const auto & s : {State{0.7,0,0,0.5}, State{-0.6,0,0,-0.4},
      State{0,0,0.2,0}, State{0,0.1,0,0}}) {
    const bool crab = s.vy != 0, rotate = s.yaw != 0;
    auto solve = [&](const Wheels & w) {
      return g.targets(s.vx,s.steering,rotate,s.yaw,crab,s.vy,w);
    };
    const auto align = solve({});
    if (!align) return 2;
    for (const auto & w : *align) if (w.speed != 0) return 3;
    const auto run = solve(*align);
    if (!run) return 4;
    const auto state = g.feedback(*run);
    if (!state || std::abs(state->vx - s.vx) > 1e-6 || std::abs(state->vy - s.vy) > 1e-6 ||
        std::abs(state->yaw - s.yaw - s.vx*std::tan(s.steering)/g.length) > 1e-6 ||
        std::abs(state->steering - s.steering) > 1e-6) return 5;
  }
  Wheels bad{};
  bad[0].speed = 10;
  if (g.feedback(bad) || g.targets(0,0,true,0.4,false,0,{}) ||
      g.targets(0,0,false,0,true,0.2,{})) return 6;
  const auto limited = g.targets(10,0,false,0,false,0,{});
  if (!limited || std::abs((*limited)[0].speed - g.speed_limit) > 1e-6) return 7;
  return 0;
}
