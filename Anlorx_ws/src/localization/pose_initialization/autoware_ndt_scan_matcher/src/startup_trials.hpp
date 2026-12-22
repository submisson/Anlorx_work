// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <future>
#include <vector>

namespace autoware::ndt_scan_matcher
{
// Each worker owns its mutable matcher. Each trial has a distinct output slot.
// The caller can consume the slots in sampling order after all workers finish.
template<class Evaluate>
void run_startup_trials(std::size_t count, std::size_t workers, Evaluate evaluate)
{
  if (count == 0) return;
  workers = std::clamp<std::size_t>(workers, 1, count);
  std::atomic<std::size_t> next{0};
  const auto work = [&](std::size_t worker) {
    for (;;) {
      const auto i = next.fetch_add(1, std::memory_order_relaxed);
      if (i >= count) return;
      evaluate(worker, i);
    }
  };
  // Future destructors wait even if evaluation or thread creation throws.
  // Keep them inside the lifetime of work, next and evaluate.
  std::vector<std::future<void>> jobs;
  jobs.reserve(workers - 1);
  for (std::size_t w = 1; w < workers; ++w) {
    jobs.emplace_back(std::async(std::launch::async, work, w));
  }
  work(0);
  for (auto & job : jobs) job.get();
}
}  // namespace autoware::ndt_scan_matcher
