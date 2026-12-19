#pragma once
#include "sdk_preview.hpp"
#include "yaw_controller.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gy {
struct Limits {
  double gross_factor = 2.0;  // multiple of project upper bounds
  bool retry_stop = true;
  SpeedLimits caps{};
};

// No calls from the subscriber or signal handler. The caller must stop ticking
// after a fault and call finish() on this same thread before releasing Backend.
template<class Backend>
class Session {
 public:
  Session(Backend &backend, Clock::duration timeout, Limits limits, double period,
          YawSettings yaw = {})
      : sdk_(backend), bridge_(timeout),
        limits_(limits), output_{*this, false, limits.caps},
        yaw_(yaw, period) {}
  Session(const Session &) = delete;
  Session &operator=(const Session &) = delete;

  bool move_failed() const { return move_failed_; }
  bool failed() const { return failed_; }
  bool active() const { return pending_stop_; }

  // Poll before taking a snapshot. A blocking query cannot extend freshness.
  bool check_control() {
    if (failed_ || closed_) return false;
    const int code = call([&] { return sdk_.GetSdkSwitch(); });
    authorized_ = code == 1;
    if (authorized_) return true;
    bridge_.tick({}, code, *this);
    if (code != 0 || pending_stop_) fault("GetSdkSwitch", code);
    return false;
  }

  void receive(Velocity v, Clock::time_point when, Heading pose = {}) {
    incoming_ = v; incoming_stamp_ = when;
    bridge_.receive(v, when);
    yaw_.receive(v, pose, when);
  }

  void tick(Clock::time_point now, Heading pose = {}) {
    if (failed_ || closed_ || !authorized_) return;
    authorized_ = false;
    raw_ = incoming_;
    received_ = incoming_stamp_;
    now_ = now;
    current_ = pose;
    bridge_.tick(now, 1, *this);
  }

  void finish(State exit_reason = State::shutdown) {
    if (closed_) return;
    closed_ = true;
    if (!failed_) reason_ = exit_reason;
    // Move errors can be ambiguous (including RPC timeouts). Attempt a
    // controlled stop even if the last Move never returned success.
    const int attempts = limits_.retry_stop ? 2 : (stop_failed_ ? 0 : 1);
    for (int attempt = 0; pending_stop_ && attempt < attempts; ++attempt) {
      const int control = call([&] { return sdk_.GetSdkSwitch(); });
      if (control != 1) {
        std::fprintf(stderr, "StopMove SKIPPED reason=%s control=%d (no authority)\n",
                     label(reason_), control);
        fault("cannot confirm stop authority", control);
        break;
      }
      StopMove();
    }
    if (pending_stop_) std::fprintf(stderr, "STOP UNCONFIRMED: check robot immediately\n");
    report(failed_ ? State::fault : State::shutdown);
  }

 private:
  friend class Bridge;
  void send(Velocity v) {
    // Keep the 0.7 gross-input guard separate from normal proportional limits.
    const double k = limits_.gross_factor;
    if (v.forward > 2.5*k || v.forward < -1.0*k ||
        std::abs(v.lateral) > .4*k || std::abs(v.yaw) > .5*k) {
      stop(State::gross_input);
      return;
    }
    v.yaw = yaw_.update(yaw_.upstream(v), current_, now_);
    if (yaw_.feedback_missing()) {
      output_.stop(State::no_heading);
      return;
    }
    const auto &c = limits_.caps;
    const Velocity requested = v;
    double scale = 1;
    auto bound = [&](double value, double cap, double edge) {
      // Use a small margin at the SDK's open endpoints, even after float conversion.
      const double limit = std::min(cap, edge - 1e-6);
      if (std::abs(value) > limit) scale = std::min(scale, limit / std::abs(value));
      return limit;
    };
    const double x = v.forward < 0 ? c.reverse : c.forward;
    if (std::abs(v.forward) > x) scale = x / std::abs(v.forward);
    const double y = bound(v.lateral,c.lateral,.4);
    const double z = bound(v.yaw,c.yaw,.5);
    if (scale == 0) { stop(State::disabled_axis); return; }
    v = {std::clamp(v.forward*scale,-x,x), std::clamp(v.lateral*scale,-y,y),
         std::clamp(v.yaw*scale,-z,z)};
    const bool low = v.forward != 0 && std::abs(v.forward) < .2;
    if (low) v.forward = 0;
    if ((low || scale < 1) && now_ >= next_warning_) {
      std::fprintf(stderr, "LIMIT scale=%.7g low_vx=%d requested=(%.9g,%.9g,%.9g) out=(%.9g,%.9g,%.9g)\n",
                   scale, int(low), requested.forward, requested.lateral, requested.yaw,
                   v.forward,v.lateral,v.yaw);
      next_warning_ = now_ + std::chrono::seconds(1);
    }
    if (low && !v.lateral && !v.yaw) { stop(State::low_forward); return; }
    output_.send(v);
  }
  void stop(State reason) {
    yaw_.reset();
    output_.stop(reason);
  }
  friend struct SdkOutput<Session>;
  template<class F> static int call(F fn) {
#ifdef __cpp_exceptions
    try { return fn(); }
    catch (...) { return std::numeric_limits<int>::min(); }
#else
    return fn();
#endif
  }
  void fault(const char *op, int code) {
    failed_ = true;
    std::fprintf(stderr, "%s failed or unavailable (%d); inhibiting motion\n", op, code);
  }
  void report(State state) {
    reason_ = state;
    sdk_.report(state);
  }

  void StopMove() {
    if (!pending_stop_) return;
    const double age = std::chrono::duration<double,std::milli>(now_ - received_).count();
    std::fprintf(stderr, "StopMove reason=%s attempt=%d tick_age_ms=%.1f input=(%.9g,%.9g,%.9g) last_Move=(lm=%.9g,vm=%.9g,lrm=%.9g)\n",
                 label(reason_), ++attempt_, age, raw_.forward,raw_.lateral,raw_.yaw,
                 last_.lateral,last_.forward,last_.yaw);
    const int code = call([&] { return sdk_.StopMove(); });
    std::fprintf(stderr, "StopMove reason=%s rc=%d\n",label(reason_),code);
    if (code != 0) { stop_failed_ = true; fault("StopMove", code); return; }
    pending_stop_ = false;
    output_.moving = false;
    last_ = {};
  }

  void Move(double lm, double vm, double lrm) {
    pending_stop_ = true;
    attempt_ = 0;
    last_ = {vm,lm,lrm};
    const int code = call([&] { return sdk_.Move(lm, vm, lrm); });
    if (code != 0) { move_failed_ = true; reason_ = State::move_failed; fault("Move", code); }
  }

  Backend &sdk_;
  Bridge bridge_;
  Limits limits_;
  State reason_ = State::waiting;
  int attempt_ = 0;
  SdkOutput<Session> output_;
  YawController yaw_;
  Heading current_{};
  Velocity last_{}, raw_{}, incoming_{};
  Clock::time_point now_{}, received_{}, incoming_stamp_{}, next_warning_{};
  bool failed_ = false, closed_ = false, pending_stop_ = false, authorized_ = false;
  bool move_failed_ = false, stop_failed_ = false;
};
}  // namespace gy
