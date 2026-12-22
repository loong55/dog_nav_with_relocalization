#include "session.hpp"
#include <cstdio>
#include <cstdlib>
using namespace std::chrono_literals;
#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #expr); std::exit(1); } } while (false)
using namespace gy;
struct Mock {
  int moves = 0, stops = 0, control = 1;
  Velocity out{};
  int GetSdkSwitch() { return control; }
  int Move(double lm, double vm, double lrm) {
    out = {vm, lm, lrm}; ++moves; return 0;
  }
  int StopMove() { out = {}; ++stops; return 0; }
  void report(State) {}
};
bool near(double a, double b) { return std::abs(a-b) < 1e-9; }

int main() {
  Clock::time_point t{};
  YawSettings cfg;
  cfg.enabled = true;
  CHECK(cfg.valid());
  Mock sdk;
  Session<Mock> s(sdk, 200ms, {}, .05, cfg);
  auto tick = [&] {
    if (s.check_control()) s.tick(t);
    t += 50ms;
  };
  auto input = [&](Velocity v) {
    s.receive(v,t);
    tick();
    CHECK(sdk.out.forward == v.forward && sdk.out.lateral == v.lateral);
  };
  input({.3,0,0});
  CHECK(sdk.out.yaw == 0);
  input({.3,.1,0});
  CHECK(near(sdk.out.yaw, .05));
  for (int i=0; i<8; ++i) input({.3,.1,0});
  CHECK(near(sdk.out.yaw, cfg.kp * std::atan2(.1,.3)));
  std::printf("PASS steady Move(%.3f, %.3f, %.6f)\n",sdk.out.lateral,sdk.out.forward,sdk.out.yaw);
  s.receive({.3,-.1,0},t);
  tick();
  CHECK(sdk.stops == 0 && s.active() && sdk.out.lateral == -.1 && !sdk.out.yaw);
  input({.3,-.1,0});
  CHECK(near(sdk.out.yaw,-.05));
  input({.3,-.001,0});
  CHECK(!sdk.out.yaw);
  input({0,0,0});
  input({0,.02,0});
  CHECK(!sdk.out.yaw);
  for (int i=0;i<10;++i) input({0,.2,0});
  CHECK(near(sdk.out.yaw,.35));
  input({0,0,0});
  input({-.3,.1,0});
  CHECK(!sdk.out.yaw);
  input({0,0,.23});
  CHECK(sdk.out.yaw == .23);
  input({.3,.1,.17});
  CHECK(near(sdk.out.yaw,.05));
  const int before = sdk.stops;
  input({.3,.1,-.0001});
  CHECK(near(sdk.out.yaw,.10) && sdk.stops == before);
  input({.3,.1,0});
  CHECK(near(sdk.out.yaw,.15) && sdk.stops == before);
  std::puts("PASS yaw sign transition, XY unchanged, deadband, cap, reverse, P ownership and pure spin");
  s.receive({.3,.1,NAN},t); tick();
  CHECK(!s.active());
  input({.3,.1,0});
  const int count = sdk.moves;
  tick(); tick(); tick(); tick();
  CHECK(sdk.moves == count+3 && !s.active());
  input({.3,.1,0});
  CHECK(near(sdk.out.yaw,.05));
  sdk.control=0; tick();
  CHECK(s.failed());
  std::puts("PASS invalid, expired, reset after timeout, control loss");

  {
    Mock replay;
    Limits legacy; legacy.min_forward_abs = .2;
    Session<Mock> run(replay, 200ms, legacy, .05, cfg);
    auto push = [&](Velocity v) {
      run.receive(v,t);
      CHECK(run.check_control());
      run.tick(t);
      t += 50ms;
    };
    for (double vx : {1.4,2.0,1.9,1.4,2.,1.4}) push({vx,0,0});
    CHECK(replay.moves == 6 && replay.stops == 0);
    for (double vy : {.01,-.01,.01,-.01}) push({.5,vy,0});
    for (double wz : {.02,-.02,.02,-.02}) push({.5,0,wz});
    CHECK(replay.moves == 14 && !replay.stops && !replay.out.yaw);
    for (double vx : {.25,.19,.1,.2,.18,.21}) push({vx,0,0});
    CHECK(replay.moves == 17 && replay.stops == 2);
    std::puts("PASS velocity mode: upper 6/0, sign jitter 8/0, pure low vx 3/2 (Move/StopMove)");
    run.finish();
  }
  cfg.use_odom = true;
  cfg.stop_on_feedback_loss = false;  // compatibility policy, dry-run only
  cfg.slew = 10;
  const double pi = std::acos(-1.);
  auto pose = [&](double a) {
    return quaternion_heading(0,0,std::sin(a/2),std::cos(a/2),t);
  };
  CHECK(!quaternion_heading(0,0,0,0,t).valid);
  Mock drive;
  Session<Mock> closed(drive, 200ms, {}, .05, cfg);
  auto step = [&](Heading h) {
    CHECK(closed.check_control());
    closed.tick(t,h);
    CHECK(drive.out.forward == .3 && drive.out.lateral == .1);
    t += 50ms;
  };
  closed.receive({.3,.1,0},t);
  step({});
  CHECK(!drive.out.yaw);
  const auto start = pose(pi-.10);
  closed.receive({.3,.1,0},t,start);
  step(start);
  CHECK(near(drive.out.yaw, cfg.kp * std::atan2(.1,.3)));
  step(pose(-pi+.04));
  CHECK(near(drive.out.yaw,cfg.kp*(std::atan2(.1,.3)-.14)));
  step(pose(-pi+.40));  // overshoot: generated omega crosses zero, XY stays live
  CHECK(drive.out.yaw==0);
  CHECK(!drive.stops);
  step(start);
  CHECK(drive.out.yaw==0);
  auto again = pose(0);
  closed.receive({.3,.1,0},t,again);
  step(again);
  step(pose(std::atan2(.1,.3)));
  CHECK(drive.out.yaw == 0 && !drive.stops);
  closed.receive({.3,.1,0},t,pose(0));
  step(pose(0));
  step(pose(.55));
  CHECK(!drive.out.yaw);
  step(pose(.55));
  CHECK(drive.out.yaw < 0 && !drive.stops);
  std::puts("PASS odometry wrap, convergence and stale feedback, same XY");
  cfg.stop_on_feedback_loss = true;
  Mock guarded;
  Session<Mock> strict(guarded, 200ms, {}, .05, cfg);
  auto update = [&](Heading h) {
    CHECK(strict.check_control());
    strict.tick(t,h);
  };
  strict.receive({.3,.1,0},t);
  update({});
  CHECK(!guarded.moves);
  const auto ref = pose(0);
  strict.receive({.3,.1,0}, t, ref);
  update(ref);
  CHECK(guarded.moves == 1);
  t += 150ms;
  update(ref);
  CHECK(guarded.stops == 1 && !strict.active());
  update(pose(0));
  CHECK(guarded.moves == 1);
  strict.receive({.3,.1,0},t,pose(0));
  update(pose(0));
  CHECK(guarded.moves == 2);
  strict.finish();
  std::puts("PASS odom watchdog stops once and requires fresh command");
  cfg.max_rate = .5;
  CHECK(!cfg.valid());
  std::puts("PASS unsafe yaw limit rejected");
}
