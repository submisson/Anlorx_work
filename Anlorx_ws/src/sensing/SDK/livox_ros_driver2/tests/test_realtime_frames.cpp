#include "../src/comm/realtime_frames.h"
#include <stdexcept>
#include <vector>
#include <iostream>
#include <future>
#include <chrono>

using livox_ros::FrameWindow;
using Action = FrameWindow::Action;

void check(bool ok) {
  if (!ok) throw std::runtime_error("Live LiDAR test failed");
}

int main() {
  FrameWindow l2, l3, l4, l5;
  for (auto* stream : {&l2, &l3, &l4, &l5}) {
    check(stream->OnPacket(21, 100) == Action::Accumulate);
    check(stream->OnPacket(98, 100) == Action::Accumulate);
  }
  // Each device flushes its own previous frame even if the first packet
  // arrives after the exact boundary or other devices went silent.
  check(l2.OnPacket(103, 100) == Action::EmitPrevious);
  check(l3.OnPacket(119, 100) == Action::EmitPrevious);
  check(l4.OnPacket(220, 100) == Action::DropPrevious);
  check(l5.OnPacket(106, 100) == Action::EmitPrevious);
  check(l2.OnPacket(99, 100) == Action::DropPacket);
  check(l2.OnPacket(107, 100) == Action::Accumulate);
  check(l2.OnPacket(202, 100) == Action::EmitPrevious);
  check(l4.OnPacket(303, 100) == Action::EmitPrevious);

  livox_ros::LatestFrames<std::vector<int>, 4> pending;
  pending.Store(0, {1});
  pending.Store(1, {11});
  pending.Store(2, {21});
  for (int i=2; i<=100; ++i) pending.Store(0, {i});
  pending.Store(3, {31});
  std::vector<int> frame;
  check(pending.Take(0, frame) && frame == std::vector<int>{100});
  check(!pending.Take(0, frame));
  check(pending.Take(1, frame) && frame == std::vector<int>{11});
  check(pending.Take(2, frame) && frame == std::vector<int>{21});
  check(pending.Take(3, frame) && frame == std::vector<int>{31});
  const auto counts = pending.TakeCounts(0);
  check(counts.generated == 100 && counts.replaced == 99);
  check(pending.TakeCounts(0).generated == 0);
  // A blocked sender on channel zero cannot prevent channel one from sending.
  auto reader = std::async(std::launch::async, [&pending] {
    std::vector<int> msg;
    for (int i=0; i<100; ++i) {
      if (!pending.Wait(1, msg) || msg[0] != i) return false;
      pending.Store(2, {i});
    }
    return !pending.Wait(1, msg);
  });
  for (int i=0; i<100; ++i) {
    pending.Store(0, {i});
    pending.Store(1, {i});
    check(pending.Wait(2, frame) && frame[0] == i);
  }
  check(pending.Wait(0, frame) && frame[0] == 99);
  pending.Close();
  check(reader.wait_for(std::chrono::seconds(2)) == std::future_status::ready && reader.get());
  pending.Store(2, {4});
  check(!pending.Wait(2, frame));
  pending.Reset();
  pending.Store(2, {5});
  check(pending.Wait(2, frame) && frame[0] == 5);
  std::cout << "Passed live LiDAR frame tests\n";
}
