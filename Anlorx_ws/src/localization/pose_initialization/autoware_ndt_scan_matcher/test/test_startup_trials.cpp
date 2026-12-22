// SPDX-License-Identifier: Apache-2.0
#include "../src/startup_trials.hpp"

#include <array>
#include <atomic>
#include <iostream>
#include <stdexcept>
#include <thread>

using autoware::ndt_scan_matcher::run_startup_trials;

int main()
{
  for (const auto count : {0U, 1U, 3U, 100U, 201U}) {
    for (const auto workers : {1U, 2U, 4U}) {
      std::array<std::atomic<unsigned>, 201> visited{};
      std::array<std::atomic<unsigned>, 4> active{};
      for (auto & v : visited) v.store(0);
      for (auto & a : active) a.store(0);
      std::array<unsigned, 201> results{};
      run_startup_trials(count, workers, [&](std::size_t w, std::size_t i) {
        if (w >= workers || i >= count || active[w]++ || visited[i]++) {
          throw std::logic_error("duplicate index or shared worker");
        }
        std::this_thread::yield();
        results[i] = i * 7 + 1;
        --active[w];
      });
      for (unsigned i = 0; i < count; ++i) {
        if (results[i] != i * 7 + 1 || visited[i] != 1) return 1;
      }
    }
  }
  std::atomic<int> active{0};
  try {
    run_startup_trials(100, 4, [&](std::size_t, std::size_t i) {
      if (i == 2) throw std::runtime_error("injected failure");
      ++active;
      std::this_thread::yield();
      --active;
    });
    return 2;
  } catch (const std::runtime_error &) {
    if (active.load() != 0) return 3;
  }
  std::cout << "Startup trial slots, ordering and exception cleanup passed\n";
}
