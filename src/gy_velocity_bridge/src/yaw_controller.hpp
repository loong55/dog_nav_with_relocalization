#pragma once
#include "bridge.hpp"
#include <algorithm>
#include <cmath>

namespace gy {
struct Heading {
  double angle = 0;
  Clock::time_point stamp{};
  bool valid = false;
};

inline Heading quaternion_heading(double x, double y, double z, double w,
                                  Clock::time_point stamp) {
  const double n = x*x + y*y + z*z + w*w;
  if (!std::isfinite(n) || n < .9 || n > 1.1) return {};
  return {std::atan2(2*(w*z + x*y), n - 2*(y*y + z*z)), stamp, true};
}

struct YawSettings {
  bool enabled = false;
  bool use_odom = false;
  bool follow_reverse = false;
  bool stop_on_feedback_loss = true;
  double kp = 0.8;
  double min_speed = 0.05;
  double deadband = 0.06;
  double max_rate = 0.35;
  double slew = 1.0;
  std::chrono::milliseconds feedback_timeout{150};

  bool valid() const {
    return std::isfinite(kp) && kp > 0 && std::isfinite(min_speed) && min_speed > 0 &&
           deadband >= 0 && deadband < 3.141592653589793 &&
           max_rate > 0 && max_rate < .5 && std::isfinite(slew) && slew > 0 &&
           feedback_timeout.count() > 0 && feedback_timeout.count() <= 60000;
  }
};

// Returns only omega. Body-frame atan2 is already a relative heading error.
// With feedback, anchor each new command to the pose at reception. A repeated
// worker tick must NOT move that target when the chassis turns.
class YawController {
 public:
  YawController(YawSettings settings, double period) : cfg_(settings), period_(period) {}
  void reset() { tracking_ = false; rate_ = 0; missing_ = false; }
  bool feedback_missing() const { return missing_; }
  // One yaw owner during translation. Preserve explicit in-place spins.
  double upstream(Velocity v) const {
    return cfg_.enabled && (v.forward != 0 || v.lateral != 0) ? 0 : v.yaw;
  }
  void receive(Velocity v, Heading at_input, Clock::time_point stamp) {
    missing_ = false;
    if (!cfg_.enabled || upstream(v) != 0 || !std::isfinite(v.forward) ||
        !std::isfinite(v.lateral) || (!cfg_.follow_reverse && v.forward < 0) ||
        std::hypot(v.forward, v.lateral) < cfg_.min_speed) {
      reset();
      return;
    }
    if (cfg_.use_odom && !fresh(at_input, stamp)) {
      reset();
      missing_ = cfg_.stop_on_feedback_loss;
      return;
    }
    target_ = std::atan2(v.lateral, v.forward);
    if (cfg_.use_odom) target_ += at_input.angle;
    tracking_ = true;
  }

  double update(double upstream, Heading current, Clock::time_point t) {
    if (!tracking_ || upstream != 0) return upstream;
    if (cfg_.use_odom && !fresh(current, t)) {
      reset();  // require a new velocity and fresh pose before resuming
      missing_ = cfg_.stop_on_feedback_loss;
      return 0;
    }
    const double diff = target_ - (cfg_.use_odom ? current.angle : 0);
    const double error = std::atan2(std::sin(diff), std::cos(diff));
    const double dt = rate_ == 0 ? period_ :
        std::clamp(std::chrono::duration<double>(t - last_).count(), 0., period_);
    last_ = t;
    // Cross zero on generated yaw only, leaving translation live.
    if (std::abs(error) <= cfg_.deadband || rate_ * error < 0) return rate_ = 0;
    const double magnitude = std::min({cfg_.max_rate, cfg_.kp * std::abs(error),
                                       std::abs(rate_) + cfg_.slew * dt});
    return rate_ = std::copysign(magnitude, error);
  }

 private:
  bool fresh(Heading h, Clock::time_point t) const {
    return h.valid && std::isfinite(h.angle) && t >= h.stamp &&
           t - h.stamp < cfg_.feedback_timeout;
  }
  YawSettings cfg_;
  double period_, target_ = 0, rate_ = 0;
  Clock::time_point last_{};
  bool tracking_ = false, missing_ = false;
};
}  // namespace gy
