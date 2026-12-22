#pragma once
#include "bridge.hpp"
#include <cstdint>

namespace gy {
enum class Action { idle, move, move_result, stop, stop_result, locked, reset, init };
constexpr const char *action_name(Action op) {
  switch (op) {
    case Action::idle: return "idle";
    case Action::move: return "Move";
    case Action::move_result: return "Move_result";
    case Action::stop: return "StopMove";
    case Action::stop_result: return "StopMove_result";
    case Action::locked: return "FAULT_LOCKED";
    case Action::reset: return "reset";
    case Action::init: return "init";
  }
  return "unknown";
}

struct Event {
  Action action{};
  State state{};
  int control = -1;
  int rc = 0;  // only meaningful for init, Move_result, StopMove_result
  Velocity command{};
  double scale = 1;
  bool spin = false, low = false;
  int64_t input_ns = 0;
  double age_ms = -1; // age at decision (not at RPC return)
};

struct TraceSink {
  virtual ~TraceSink() = default;
  virtual void record(Event e) noexcept = 0;
};
}  // namespace gy
