#pragma once
#include "bridge.hpp"

namespace gy {
// Project limits, not a vendor capability guarantee. Zero disables an axis. Never round small inputs up.
constexpr bool in_move_range(Velocity v) {
  return v.lateral > -0.4 && v.lateral < 0.4 &&
         v.yaw > -0.5 && v.yaw < 0.5 &&
         (v.forward == 0 || (v.forward >= 0.2 && v.forward <= 1.49) ||
          (v.forward >= -0.49 && v.forward <= -0.2));
}

// Operator bounds may tighten but never extend the project envelope.
struct SpeedLimits {
  double forward = 1.49, reverse = 0.49, lateral = .4, yaw = .5;
  constexpr bool valid() const {
    return forward >= 0 && forward <= 1.49 && reverse >= 0 && reverse <= 0.49 &&
           lateral >= 0 && lateral <= .4 && yaw >= 0 && yaw <= .5;
  }
  constexpr bool permits(Velocity v) const {
    return in_move_range(v) && v.forward <= forward && v.forward >= -reverse &&
           v.lateral >= -lateral && v.lateral <= lateral &&
           v.yaw >= -yaw && v.yaw <= yaw;
  }
};

// Both modes share this single axis mapping at the SDK boundary.
template <class Backend>
struct SdkOutput {
  Backend &sdk;
  bool moving = false;
  SpeedLimits caps{};

  constexpr void send(Velocity v) {
    if (!caps.permits(v)) {
      stop(State::out_of_range);
    } else if (v.forward == 0 && v.lateral == 0 && v.yaw == 0) {
      stop(State::zero);
    } else {
      sdk.report(State::active);
      moving = true;
      sdk.Move(v.lateral, v.forward, v.yaw);
    }
  }

  constexpr void stop(State reason) {
    sdk.report(reason);
    if (moving && reason != State::no_control) sdk.StopMove();
    moving = false;
  }
};
}  // namespace gy
