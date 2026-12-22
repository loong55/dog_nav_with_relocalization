#pragma once

#include <chrono>
#include <limits>

namespace gy {
using Clock = std::chrono::steady_clock;
struct Velocity {
  double forward, lateral, yaw;
};

template <class Twist>
constexpr Velocity extract(const Twist &msg, bool sdk_axes = false) {
  if (sdk_axes) return {msg.linear.y, msg.linear.x, msg.angular.z};
  return {msg.linear.x, msg.linear.y, msg.angular.z};
}

enum class State { waiting, active, invalid, expired, no_control, zero, out_of_range,
                   shutdown, fault, low_forward, no_heading, move_failed, gross_input, disabled_axis };

constexpr const char *label(State state) {
  switch (state) {
    case State::waiting: return "waiting";
    case State::active: return "active";
    case State::invalid: return "NaN_or_Inf";
    case State::expired: return "cmd_timeout";
    case State::no_control: return "control_lost";
    case State::zero: return "zero_command";
    case State::out_of_range: return "sdk_range_guard";
    case State::shutdown: return "shutdown";
    case State::fault: return "worker_fault";
    case State::low_forward: return "below_min_vx_no_other_motion";
    case State::no_heading: return "yaw_feedback_missing_or_stale";
    case State::move_failed: return "Move_failed";
    case State::gross_input: return "gross_overspeed";
    case State::disabled_axis: return "axis_limit_zero";
  }
  return "unknown";
}

// The worker owns Bridge. ROS writes a separate latest-value mailbox.
class Bridge {
 public:
  constexpr explicit Bridge(Clock::duration timeout) : timeout_(timeout) {}

  constexpr void receive(Velocity v, Clock::time_point now) {
    latest_ = v;
    received_ = now;
    pending_ = true;
  }

  template <class Output>
  constexpr void tick(Clock::time_point now, int sdk_switch, Output &out) {
    if (sdk_switch != 1) {
      pending_ = false;
      state_ = State::no_control;
    } else if (pending_) {
      const auto &v = latest_;
      if (!finite(v.forward) || !finite(v.lateral) || !finite(v.yaw)) {
        state_ = State::invalid;
      } else if (now < received_ || now - received_ >= timeout_) {
        state_ = State::expired;
      } else {
        state_ = State::active;
        out.send(v);
        return;
      }
      pending_ = false;
    } else if (state_ == State::no_control) {
      state_ = State::waiting;
    }
    out.stop(state_);
  }

 private:
  static constexpr bool finite(double value) {
    constexpr auto max = std::numeric_limits<double>::max();
    return value == value && value >= -max && value <= max;
  }
  Clock::duration timeout_;
  Clock::time_point received_{};
  Velocity latest_{};
  bool pending_ = false;
  State state_ = State::waiting;
};
}  // namespace gy
