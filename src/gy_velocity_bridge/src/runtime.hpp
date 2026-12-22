#pragma once
#include "backend.hpp"
#include "trace_queue.hpp"
#include "session.hpp"
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace gy {
struct Sample {
  Velocity v{};
  Clock::time_point stamp{};
  bool fresh = false;
  Heading at_input{}, current{};
  int64_t input_ns = 0;
};

// One-slot mailbox. Never hold this lock while waiting for the SDK.
class Mailbox {
 public:
  void receive(Velocity v, int64_t input_ns = 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = {v, Clock::now(), true, pose_, {}, input_ns};
  }
  void heading(double x, double y, double z, double w) {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = quaternion_heading(x, y, z, w, Clock::now());
  }
  Sample take() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto sample = latest_;
    sample.current = pose_;
    latest_.fresh = false;
    return sample;
  }
  void lock_motion(bool stop_ok) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = {};
    resettable_ = stop_ok;
    reset_requested_ = false;
  }
  bool request_reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed() || !resettable_ || reset_requested_ || !idle()) return false;
    reset_requested_ = true;
    return true;
  }
  bool consume_reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!reset_requested_) return false;
    reset_requested_ = false;
    return true;
  }
  bool unlock_after_check(bool authorized) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed() || !authorized || !resettable_ || !idle()) return false;
    latest_ = {};
    resettable_ = reset_requested_ = false;
    return true;
  }
  void close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
    }
    cv_.notify_all();
  }
  bool closed() const { return closed_.load(); }
  void wait(Clock::time_point until) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_until(lock, until, [this] { return closed(); });
  }
 private:
  bool idle() const {
    const auto &v = latest_.v;
    return !latest_.fresh || (v.forward == 0 && v.lateral == 0 && v.yaw == 0);
  }
  bool resettable_ = false, reset_requested_ = false;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::atomic<bool> closed_{false};
  Sample latest_;
  Heading pose_{};
};

struct Settings {
  std::chrono::milliseconds period{50}, timeout{450};
  Limits limits;
  YawSettings yaw;
  bool hardware = false;
};

inline void validate(const Settings &s) {
  if (!s.yaw.valid()) throw std::invalid_argument("invalid yaw controller parameters");
  if (!s.limits.caps.valid())
    throw std::invalid_argument("speed limits must be nonnegative and within SDK bounds");
  if (s.yaw.enabled && s.yaw.max_rate > s.limits.caps.yaw)
    throw std::invalid_argument("yaw_max_rate must not exceed max_wz");
  if (s.hardware && s.yaw.use_odom && !s.yaw.stop_on_feedback_loss)
    throw std::invalid_argument("sdk odom mode requires stop_on_feedback_loss");
  if (!(s.limits.spin_xy_epsilon >= 0 && s.limits.spin_xy_epsilon <= .05 &&
        s.limits.min_forward_abs >= 0 && s.limits.min_forward_abs <= .2))
    throw std::invalid_argument("require spin_xy_epsilon in [0,.05], min_forward_abs in [0,.2]");
  if (!(s.limits.gross_factor >= 1 && s.limits.gross_factor <= 2))
    throw std::invalid_argument("gross_factor must be within [1,2]");
  if (s.period.count() <= 0 || s.period >= s.timeout || s.timeout.count() > 60000)
    throw std::invalid_argument("require 0 < period_ms < timeout_ms <= 60000");
}

// All SDK calls, including init and destruction, belong to the worker.
template<class Output, class Running>
bool run_loop(Output &out, Mailbox &box, const Settings &s, Running running,
              std::function<void()> ready = {}, TraceSink *trace = nullptr) {
  validate(s);
  const int rc = out.init();
  if (trace) trace->record({Action::init, rc ? State::fault : State::waiting, -1, rc});
  if (rc != 0) throw std::runtime_error("SDK init failed: " + std::to_string(rc));
  for (;;) {
    Session<Output> session(out, s.timeout, s.limits,
                            std::chrono::duration<double>(s.period).count(), s.yaw, trace);
    bool had_control = !s.hardware;
    bool lost_control = false;
    try {
      while (running() && !box.closed() && !session.failed()) {
        const auto start = Clock::now();
        const bool control = session.check_control();
        const auto sample = box.take();
        if (!control && s.hardware) {
          std::fprintf(stderr, "SDK control not confirmed; restart required\n");
          lost_control = true;
          break;
        }
        if (!running() || box.closed() || session.failed()) break;
        if (control && ready) {
          ready();
          ready = {};
        }
        // Drop inputs received before first confirmed grant or during a loss.
        if (control && had_control) {
          if (sample.fresh) session.receive(sample.v, sample.stamp, sample.at_input, sample.input_ns);
          session.tick(Clock::now(), sample.current);
        }
        had_control = control;
        if (session.failed()) break;
        // After an overrun, re-check control and freshness without another
        // full period of delay. Never replay missed ticks.
        box.wait(start + s.period);
      }
    } catch (...) {
      session.finish(State::fault);
      throw;
    }
    session.finish();
    if (!session.move_failed()) return !session.failed() && !lost_control;
    box.lock_motion(!session.active());
    auto next_locked_report = Clock::now();
    std::fprintf(stderr, "FAULT_LOCKED: Move failed. %s\n",
        session.active() ? "STOP UNCONFIRMED. Manual intervention required; reset disabled."
                         : "Verify standstill, stop navigation, then request ~/reset_fault.");
    while (running() && !box.closed()) {
      if (trace && Clock::now() >= next_locked_report) {
        trace->record({Action::locked, State::move_failed});
        next_locked_report = Clock::now() + std::chrono::seconds(1);
      }
      if (box.consume_reset()) {
        bool authorized = false;
        try { authorized = out.GetSdkSwitch() == 1; } catch (...) {}
        if (box.unlock_after_check(authorized)) {
          if (trace) trace->record({Action::reset, State::waiting, 1});
          std::fprintf(stderr, "RESET OK: waiting for fresh CMD\n");
          break;
        }
        std::fprintf(stderr, "RESET REJECTED: check control and idle input\n");
      }
      box.wait(Clock::now() + s.period);
    }
    if (!running() || box.closed()) return !session.active();
  }
}
}  // namespace gy
