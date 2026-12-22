#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <utility>

namespace livox_ros {

// Each device has its own state. Bucket boundaries use host Unix time.
class FrameWindow {
 public:
  enum class Action { Accumulate, EmitPrevious, DropPrevious, DropPacket };

  Action OnPacket(uint64_t arrival_ns, uint64_t period_ns) {
    const auto bucket = arrival_ns / period_ns;
    if (!started_) {
      started_ = true;
      bucket_ = bucket;
      return Action::Accumulate;
    }
    if (bucket < bucket_) {
      if (bucket_ - bucket < 10) return Action::DropPacket;
      bucket_ = bucket;
      return Action::DropPrevious;
    }
    if (bucket == bucket_) return Action::Accumulate;
    const auto action = bucket - bucket_ == 1
        ? Action::EmitPrevious : Action::DropPrevious;
    bucket_ = bucket;
    return action;
  }

 private:
  bool started_ = false;
  uint64_t bucket_ = 0;
};

template<class Frame, std::size_t Count>
class LatestFrames {
 public:
  struct Counts {
    uint64_t generated = 0, replaced = 0;
  };

  void Store(std::size_t index, Frame frame) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) return;
      ++counts_[index].generated;
      if (ready_[index]) ++counts_[index].replaced;
      frames_[index] = std::move(frame);
      ready_[index] = true;
    }
    signal_[index].notify_one();
  }

  bool Take(std::size_t index, Frame& frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_ || !ready_[index]) return false;
    return MoveFrame(index, frame);
  }

  bool Wait(std::size_t index, Frame& frame) {
    std::unique_lock<std::mutex> lock(mutex_);
    signal_[index].wait(lock, [this, index] { return closed_ || ready_[index]; });
    return !closed_ && MoveFrame(index, frame);
  }

  Counts TakeCounts(std::size_t index) {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(counts_[index], Counts{});
  }

  void Close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      ready_.fill(false);
    }
    for (auto& cv : signal_) cv.notify_all();
  }

  void Reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = false;
    ready_.fill(false);
    counts_.fill(Counts{});
  }

 private:
  bool MoveFrame(std::size_t index, Frame& frame) {
    frame = std::move(frames_[index]);
    ready_[index] = false;
    return true;
  }

  bool closed_ = false;
  std::array<Counts, Count> counts_{};
  std::array<std::condition_variable, Count> signal_;
  std::mutex mutex_;
  std::array<Frame, Count> frames_{};
  std::array<bool, Count> ready_{};
};

}  // namespace livox_ros
