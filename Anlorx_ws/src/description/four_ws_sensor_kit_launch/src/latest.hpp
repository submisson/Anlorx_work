#pragma once
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <utility>

namespace mid360 {

// One sender owns the in-flight frame. The producer can replace the next one
// even while publish() is blocked. Never execute user code under the lock.
template<class T>
class Latest {
 public:
  void put(T value) {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      if (closed_) return;
      if (pending_) ++replaced_;
      pending_.emplace(std::move(value));
    }
    ready_.notify_one();
  }

  std::optional<T> take() {
    std::unique_lock<std::mutex> guard(mutex_);
    ready_.wait(guard, [this] { return closed_ || pending_.has_value(); });
    return std::exchange(pending_, std::nullopt);
  }

  uint64_t take_replaced() {
    std::lock_guard<std::mutex> guard(mutex_);
    return std::exchange(replaced_, 0);
  }

  void close() {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      closed_ = true;
      pending_.reset();
    }
    ready_.notify_all();
  }

 private:
  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<T> pending_;
  uint64_t replaced_ = 0;
  bool closed_ = false;
};
}  // namespace mid360
