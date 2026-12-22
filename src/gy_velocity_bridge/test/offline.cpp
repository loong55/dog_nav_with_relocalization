#include "sdk_preview.hpp"
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <cassert>
#ifdef GY_CHECK_SDK_HEADER
#include <high_level_base.h>
#include <type_traits>
static_assert(std::is_same_v<decltype(&Robot::Move),
                             int32_t (Robot::*)(double, double, double)>);
static_assert(std::is_same_v<decltype(&Robot::StopMove), int32_t (Robot::*)()>);
static_assert(std::is_same_v<decltype(&Robot::GetSdkSwitch), int32_t (Robot::*)()>);
#endif

using namespace std::chrono_literals;

struct Twist
{
  struct Vector
  {
    double x, y, z;
  } linear, angular;
};

struct Mock
{
  gy::State state{};
  gy::Velocity value{};
  int calls = 0;
  constexpr void send(gy::Velocity v)
  {
    ++calls;
    state = gy::State::active;
    value = v;
  }
  constexpr void stop(gy::State s)
  {
    ++calls;
    state = s;
    value = {};
  }
};

constexpr int run_checks(bool verbose)
{
  using gy::State;
  gy::Bridge bridge(200ms);
  gy::Clock::time_point t{};
  Mock mock;
  int checks = 0;
  auto receive = [&](double x, double y, double z)
  {
    bridge.receive(gy::extract(Twist{{x, y, 42}, {43, 44, z}}), t);
  };
  auto check = [&](const char *name, State expected, gy::Velocity v = {},
                   bool control = true)
  {
    bridge.tick(t, control, mock);
    auto a = mock.value;
    if (mock.calls != ++checks || mock.state != expected ||
        a.forward != v.forward || a.lateral != v.lateral || a.yaw != v.yaw)
    {
      std::fprintf(stderr, "FAIL %s\n", name);
      std::exit(1);
    }
    if (verbose)
      std::printf("PASS %-16s %s (%g,%g,%g)\n", name,
                  expected == State::active ? "SEND" : "STOP",
                  a.forward, a.lateral, a.yaw);
  };
  check("startup", State::waiting);
  receive(.3, 0, 0);
  check("forward", State::active, {.3, 0, 0});
  receive(0, -.2, 0);
  check("lateral", State::active, {0, -.2, 0});
  receive(0, 0, .4);
  check("yaw", State::active, {0, 0, .4});
  receive(0, 0, 0);
  check("zero", State::active);
  receive(1, 2, 3);
  receive(-.1, .2, -.3);
  check("latest", State::active, {-.1, .2, -.3});
  t += 199ms;
  check("fresh", State::active, {-.1, .2, -.3});
  t += 1ms;
  check("timeout", State::expired);
  check("still expired", State::expired);
  receive(.2, 0, 0);
  check("resume", State::active, {.2, 0, 0});
  receive(0, std::numeric_limits<double>::quiet_NaN(), 0);
  check("nan", State::invalid);
  receive(0, 0, std::numeric_limits<double>::infinity());
  check("inf", State::invalid);
  receive(1, 0, 0);
  check("lost", State::no_control, {}, false);
  check("regained", State::waiting);
  receive(.5, 0, 0);
  check("new after regain", State::active, {.5, 0, 0});
  return checks;
}

static_assert(run_checks(false) == 15, "offline bridge checks failed");

struct Recorder
{
  int moves = 0, stops = 0;
  double lm = 0, vm = 0, lrm = 0;
  gy::State state{};
  constexpr void report(gy::State s) { state = s; }
  constexpr void Move(double a, double b, double c)
  {
    ++moves;
    lm = a;
    vm = b;
    lrm = c;
  }
  constexpr void StopMove() { ++stops; }
};

constexpr bool preview_checks()
{
  using gy::State;
  gy::Bridge bridge(200ms);
  gy::Clock::time_point t{};
  Recorder sdk;
  gy::SdkOutput<Recorder> output{sdk};
  auto input = [&](double x, double y, double z)
  {
    bridge.receive(gy::extract(Twist{{x, y, 0}, {0, 0, z}}), t);
    bridge.tick(t, 1, output);
  };
  auto moved = [&](int count, double lm, double vm, double lrm)
  {
    return sdk.moves == count && sdk.lm == lm && sdk.vm == vm && sdk.lrm == lrm;
  };
  input(.3, 0, 0);
  if (!moved(1, 0, .3, 0))
    return false;
  input(0, -.2, 0);
  if (!moved(2, -.2, 0, 0))
    return false;
  input(0, 0, .4);
  if (!moved(3, 0, 0, .4))
    return false;
  input(0, 0, 0);
  if (sdk.moves != 3 || sdk.stops != 1 || sdk.state != State::zero)
    return false;
  input(-.3, .2, -.4);
  if (!moved(4, .2, -.3, -.4))
    return false;
  t += 200ms;
  bridge.tick(t, 1, output);
  bridge.tick(t, 1, output);
  if (sdk.moves != 4 || sdk.stops != 2 || sdk.state != State::expired)
    return false;
  input(.2, 0, 0);
  input(1.5, 0, 0);
  if (sdk.moves != 5 || sdk.stops != 3 || sdk.state != State::out_of_range)
    return false;
  input(.3, 0, 0);
  input(0, 0, std::numeric_limits<double>::quiet_NaN());
  if (sdk.moves != 6 || sdk.stops != 4 || sdk.state != State::invalid)
    return false;
  input(.3, 0, 0);
  bridge.tick(t, 998, output);
  if (sdk.state != State::no_control)
    return false;
  bridge.tick(t, 1, output);
  return sdk.moves == 7 && sdk.stops == 4 && sdk.state == State::waiting;
}
static_assert(preview_checks(), "SDK preview checks failed");
static_assert(!gy::in_move_range({2.501, 0, 0}) && !gy::in_move_range({-1.001, 0, 0}) &&
              !gy::in_move_range({0, .4, 0}) && gy::in_move_range({0, 0, -.85}) && !gy::in_move_range({0,0,.851}));

int main()
{
  if (run_checks(true) != 15 || !preview_checks())
    return 1;
  std::puts("PASS SDK preview");
  return 0;
}
