#pragma once
#include "trace.hpp"
#include <array>
#include <atomic>

namespace gy {
inline int64_t wall_ns() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
struct TimedEvent {
  Event data{};
  int64_t wall_ns{};
  double rpc_ms = -1;
};

// Single SDK producer, single ROS consumer. Never wait on logging or DDS.
class TraceQueue final : public TraceSink {
 public:
  void record(Event data) noexcept override {
    const auto now = Clock::now();
    double rpc = -1;
    if (data.action == Action::move || data.action == Action::stop) began_ = now;
    if (data.action == Action::move_result || data.action == Action::stop_result)
      rpc = std::chrono::duration<double,std::milli>(now - began_).count();
    const auto i = tail_.load(std::memory_order_relaxed);
    const auto next = (i+1) % entries_.size();
    if (next == head_.load(std::memory_order_acquire)) {
      ++dropped_;
      return;
    }
    entries_[i] = {data, wall_ns(), rpc};
    tail_.store(next, std::memory_order_release);
  }
  bool pop(TimedEvent &e) noexcept {
    const auto i = head_.load(std::memory_order_relaxed);
    if (i == tail_.load(std::memory_order_acquire)) return false;
    e = entries_[i];
    head_.store((i+1)%entries_.size(), std::memory_order_release);
    return true;
  }
  unsigned dropped() const { return dropped_.load(); }
 private:
  Clock::time_point began_{};
  std::array<TimedEvent,256> entries_{};
  std::atomic<unsigned> head_{0}, tail_{0}, dropped_{0};
};
}  // namespace gy
