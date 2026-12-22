#include "session.hpp"
#include <cstdlib>
#ifdef GY_NATIVE_TEST
#include "runtime.hpp"
#endif
using namespace std::chrono_literals;
using gy::Velocity;
using gy::State;
using gy::Clock;

#define CHECK(expr) do { if (!(expr)) { \
  std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #expr); std::exit(1); \
} } while (false)

struct Fake {
  int control = 1, moves = 0, stops = 0, move_result = 0, stop_result = 0;
  State state{};
  double lm{}, vm{}, lrm{};
  bool throws = false;
  int init() { return 0; }
  int GetSdkSwitch() { return control; }
  int Move(double a, double b, double c) {
    ++moves;
    lm = a; vm = b; lrm = c;
#ifdef __cpp_exceptions
    if (throws) throw 42;
#endif
    return move_result;
  }
  int StopMove() { ++stops; return stop_result; }
  void report(State s) { state = s; }
};

struct Fixture {
  Fake fake;
  gy::Session<Fake> session;
  explicit Fixture(gy::Limits limits = {}) : session(fake, 200ms, limits, .05) {}
  Clock::time_point t{};
  void send(Velocity v) {
    session.receive(v, t);
    tick();
  }
  void tick() {
    if (session.check_control()) session.tick(t);
    t += 50ms;
  }
};

struct Capture final : gy::TraceSink {
  gy::Event events[32]{};
  int count=0;
  void record(gy::Event event) noexcept override {
    CHECK(count<32);
    events[count++]=event;
  }
};
int main() {
  {
    Fake sdk;
    Capture c;
    gy::Session<Fake> s(sdk,450ms,{},.05,{},&c);
    CHECK(s.check_control());
    sdk.move_result=-1;
    s.receive({1,.3,-1.7},{},{},123456);
    s.tick(Clock::time_point{}+20ms);
    s.finish();
    using gy::Action;
    CHECK(c.count==5);
    const auto &a=c.events[0], &b=c.events[1], &stop=c.events[2], &end=c.events[3];
    CHECK(a.action==Action::move && a.command.forward==.5 && a.command.lateral==.15);
    CHECK(a.command.yaw==-.85 && a.scale==.5 && a.control==1 && a.age_ms==20 && a.input_ns==123456);
    CHECK(b.action==Action::move_result && b.rc==-1 && b.state==State::move_failed);
    CHECK(stop.action==Action::stop && stop.state==State::move_failed && stop.command.forward==0);
    CHECK(end.action==Action::stop_result && end.rc==0);
    std::puts("PASS trace preserves attempted Move, input age, failure and stop acknowledgement");
  }
  {
    struct Msg {struct XYZ {double x,y,z;} linear,angular;} m{{.3,.7,0},{0,0,-.6}};
    const auto sdk=gy::extract(m,true), ros=gy::extract(m);
    CHECK(sdk.forward==.7 && sdk.lateral==.3 && sdk.yaw==-.6);
    CHECK(ros.forward==.3 && ros.lateral==.7 && ros.yaw==-.6);
  }
  {
    Fixture f;
    f.send({0,0,-3.14});
    CHECK(f.fake.moves==1 && !f.fake.vm && !f.fake.lm && std::abs(f.fake.lrm+.85)<1e-10);
    f.send({.004,-.009,3.});
    CHECK(f.fake.moves==2 && !f.fake.vm && !f.fake.lm && std::abs(f.fake.lrm-.85)<1e-10);
    f.send({0,-2.5,0});
    CHECK(f.fake.moves==3 && !f.fake.vm && std::abs(f.fake.lm+.399999)<1e-9);
    f.send({1.,.3,-1.7});
    CHECK(f.fake.moves==4 && f.fake.vm==.5 && f.fake.lm==.15 && std::abs(f.fake.lrm+.85)<1e-10);
    f.send({.001,.1,-3.});
    CHECK(std::abs(f.fake.lm-.028333333333)<1e-9 && std::abs(f.fake.lrm+.85)<1e-10);
    f.send({.1,.02,.02});
    CHECK(f.fake.vm==.1 && f.fake.lm==.02 && f.fake.lrm==.02);
    f.send({1.5,.4,.85});
    CHECK(f.fake.vm>1.499 && f.fake.vm<1.5 && f.fake.lm<.4 && f.fake.lrm>.849);
    f.send({-.5,0,-.85});
    CHECK(f.fake.vm<-.499 && f.fake.vm>-.5 && f.fake.lrm<-.849);
    CHECK(!f.fake.stops && f.fake.moves==8);
    f.send({});
    CHECK(f.fake.stops==1 && f.fake.state==State::zero);
    std::puts("PASS spin, near-zero XY, lateral, ratio, mixed motion, field endpoints");
  }
  {
    Fixture f;
    for (double x : {1.51994671,1.54917741,1.56462691,2.5,-1.0}) {
      f.send({x,.375426539,.102344592});
      const double scale = x > 0 ? 1.499999/x : -.499999/x;
      CHECK(std::abs(f.fake.vm-x*scale)<1e-9);
      CHECK(std::abs(f.fake.lm-.375426539*scale)<1e-9);
      CHECK(std::abs(f.fake.lrm-.102344592*scale)<1e-9);
    }
    f.fake.move_result=-1;
    f.send({.3,0,0});
    f.session.finish();
    f.send({.4,0,0});
    CHECK(f.session.move_failed() && f.fake.stops==1 && f.fake.moves==6);
    std::puts("PASS Nav2 scaling and Move -1 stop/inhibit");
  }
  {
    Fake m;
    gy::Session<Fake> s(m,450ms,{},.05);
    Clock::time_point t{};
    auto tick = [&](int ms) {
      CHECK(s.check_control());
      s.tick(t+std::chrono::milliseconds(ms));
    };
    s.receive({.4,0,0},t);
    tick(0); tick(370);
    s.receive({.5,0,0},t+370ms);
    tick(400); tick(819);
    CHECK(!m.stops && m.moves==4);
    tick(820); tick(900);
    CHECK(m.stops==1 && m.moves==4 && m.state==State::expired);
    s.receive({0,0,-.2},t+910ms);
    tick(950);
    CHECK(m.moves==5 && m.lrm==-.2 && m.vm==0);
    s.finish();
    std::puts("PASS 370 ms gap, 450 ms timeout, fresh recovery");
  }

  {
    Fixture f;
    f.send({1.49,.2,-.3});
    CHECK(f.fake.vm==1.49 && f.fake.lm==.2 && f.fake.lrm==-.3);
    f.send({-.49,-.1,.3});
    CHECK(f.fake.vm==-.49 && f.fake.lrm==.3);
    f.send({2.,.2,0});
    CHECK(f.fake.lrm==0);
    f.send({3.,0,0});
    CHECK(std::abs(f.fake.vm-1.499999)<1e-9);
    f.send({-1.2,0,0});
    CHECK(std::abs(f.fake.vm+.499999)<1e-9 && !f.fake.stops);
    f.session.finish();
    std::puts("PASS Nav2 yaw and open translation endpoints");
  }
  {
    gy::Limits small;
    small.caps = {.35,.25,.2,.3};
    CHECK(small.caps.valid());
    CHECK(small.caps.permits({.35,-.2,.3}));
    for (auto bad : {Velocity{.36,0,0}, Velocity{-.26,0,0},
                     Velocity{0,-.21,0}, Velocity{0,0,.31}}) {
      Fixture f(small);
      f.send({.2,0,0});
      f.send(bad);
      CHECK(f.fake.moves == 2 && !f.fake.stops);
      CHECK(small.caps.permits({f.fake.vm,f.fake.lm,f.fake.lrm}));
    }
    small.caps.forward = 2.6;
    CHECK(!small.caps.valid());
    small.caps.forward = NAN;
    CHECK(!small.caps.valid());
    std::puts("PASS custom bounds all axes, unsafe settings rejected");
  }
  {
    Fixture f;
    f.tick();
    CHECK(!f.fake.moves && !f.fake.stops);
    f.send({.2,0,0});
    CHECK(f.fake.vm == .2 && !f.fake.lm && !f.fake.lrm);
    f.tick(); f.tick(); f.tick();
    CHECK(f.fake.moves == 4);
    f.tick(); f.tick();
    CHECK(f.fake.stops == 1 && f.fake.moves == 4 && f.fake.state == State::expired);
    f.send({-.2,0,0});
    CHECK(f.fake.vm == -.2);
    f.send({0,0,0});
    CHECK(f.fake.stops == 2 && f.fake.state == State::zero);
    f.send({0,.04,-.03});
    CHECK(f.fake.lm == .04 && f.fake.lrm == -.03 && !f.fake.vm);
    f.session.finish(); f.session.finish();
    CHECK(f.fake.stops == 3 && !f.session.failed() && !f.session.check_control());
  }
  std::puts("PASS forward/back/side/yaw, timeout, zero, exit once");
  {
    gy::Limits legacy; legacy.min_forward_abs=.2;
    Fixture f(legacy);
    for (double vx : {1.4,2.0,1.9,1.4,2.,1.4}) {
      f.send({vx,.2,-.1});
      CHECK(f.fake.vm < 1.5 && f.fake.vm >= 1.4);
      CHECK(std::abs(f.fake.vm/vx - f.fake.lm/.2) < 1e-9);
      CHECK(std::abs(f.fake.vm/vx + f.fake.lrm/.1) < 1e-9);
    }
    CHECK(f.fake.moves == 6 && !f.fake.stops);
    for (double vx : {.25,.19,.1,.2,.18,.21}) {
      f.send({vx,0,.1});
      CHECK(f.fake.vm == (vx < .2 ? 0 : vx) && f.fake.lrm == .1);
    }
    CHECK(f.fake.moves == 12 && !f.fake.stops);
    for (int i=0; i<4; ++i) {
      const int sign = i%2 ? -1 : 1;
      f.send({sign*.3,sign*.01,sign*.02});
      CHECK(f.fake.vm == sign*.3 && f.fake.lm == sign*.01 && f.fake.lrm == sign*.02);
    }
    CHECK(f.fake.moves == 16 && !f.fake.stops);
    f.send({.05,.1,0});
    CHECK(!f.fake.vm && f.fake.lm == .1 && !f.fake.stops);
    f.send({-.05,0,0}); f.tick();
    CHECK(f.fake.stops == 1 && f.fake.state == State::low_forward);
    f.send({-.5,.4,-.5});
    CHECK(f.fake.vm > -.5 && f.fake.lm < .4 && f.fake.lrm > -.5);
    CHECK(f.fake.moves == 18);
    f.session.finish();
  }
  std::puts("PASS scaling, low vx isolation, direct reversals and strict boundaries");
  {
    gy::Limits l;
    l.retry_stop = false;
    Fixture f(l);
    f.send({.3,0,0});
    f.fake.stop_result = -2;
    f.send({NAN,0,0});
    f.session.finish();
    CHECK(f.fake.stops == 1 && f.session.failed());
  }
  for (auto v : {Velocity{10,0,0}, Velocity{-10,0,0}, Velocity{0,0,100},
                  Velocity{0,-100,0}, Velocity{NAN,0,0}, Velocity{0,INFINITY,0}}) {
    Fixture f;
    f.send({.2,0,0}); f.send(v); f.tick();
    CHECK(f.fake.moves == 1 && f.fake.stops == 1);
  }
  std::puts("PASS gross inputs, dead zone, NaN and Inf");
  {
    Fixture f;
    for (int i=0; i<50; ++i)
      f.session.receive({i == 49 ? .2 : -.2,0,0}, f.t);
    f.tick();
    CHECK(f.fake.moves == 1 && f.fake.vm == .2);
    f.fake.control = 0;
    f.tick();
    CHECK(f.session.failed() && f.fake.stops == 0);
    f.session.finish();
    f.fake.control = 1;
    f.tick();
    CHECK(f.fake.moves == 1 && f.fake.stops == 0);
  }
  std::puts("PASS latest of 50, lost control, no replay");
  {
    Fixture f;
    f.session.receive({.2,0,0}, f.t);
    f.t += 200ms;  // e.g. control query was delayed
    f.tick();
    CHECK(f.fake.moves == 0 && f.fake.state == State::expired);
    // 1 second of 50 Hz input with a 20 Hz sender, simulated time.
    auto base = f.t;
    for (int ms = 0; ms < 1000; ms += 10) {
      f.t = base + std::chrono::milliseconds(ms);
      if (ms % 20 == 0) f.session.receive({.2,0,0}, f.t);
      if (ms % 50 == 0) f.tick();
    }
    CHECK(f.fake.moves == 20 && !f.fake.stops);
    f.session.finish();
    CHECK(f.fake.stops == 1);
  }
  std::puts("PASS delayed first sample, simulated 50 Hz input to 20 Hz output");
  {
    Fixture f;
    f.send({.2,0,0});
    f.fake.control = 998; f.tick();
    CHECK(f.session.failed());
    f.fake.control = 1;
    f.session.finish();
    CHECK(f.fake.stops == 1 && f.fake.moves == 1);
  }
  {
    Fixture f;
    f.fake.move_result = 998;
    f.send({.2,0,0}); f.tick(); f.session.finish();
    CHECK(f.session.failed() && f.fake.moves == 1 && f.fake.stops == 1);
  }
  {
    Fixture f;
    f.send({.2,0,0});
    f.fake.stop_result = -2;
    f.send({}); f.tick();
    CHECK(f.session.failed() && f.session.active());
    f.session.finish();
    CHECK(f.fake.moves == 1 && f.fake.stops == 3 && f.session.active());
  }
  std::puts("PASS injected SDK failures and bounded stop retry");
#ifdef __cpp_exceptions
  {
    Fixture f;
    f.fake.throws = true;
    f.send({.2,0,0}); f.session.finish();
    CHECK(f.session.failed() && f.fake.stops == 1);
  }
  std::puts("PASS thrown Move exception");
#endif
#ifdef GY_NATIVE_TEST
  {
    auto rejects = [](gy::Settings s) {
      try { gy::validate(s); } catch (const std::invalid_argument &) { return true; }
      return false;
    };
    gy::Settings bad;
    bad.hardware = true;
    bad.limits.spin_xy_epsilon = .051;
    CHECK(rejects(bad));
    bad.limits.spin_xy_epsilon = .01;
    bad.limits.min_forward_abs = -.01;
    CHECK(rejects(bad));
    bad.limits.min_forward_abs = 0;
    bad.limits.gross_factor = 2.1;
    CHECK(rejects(bad));
    bad.limits.gross_factor = 2;
    bad.yaw.enabled = bad.yaw.use_odom = true;
    bad.yaw.stop_on_feedback_loss = false;
    CHECK(rejects(bad));
    bad.yaw.stop_on_feedback_loss = true;
    bad.limits.caps.yaw = .2;
    CHECK(rejects(bad));
    std::puts("PASS SDK configuration guards");
  }
  {
    gy::Mailbox box;
    Fake mock;
    mock.move_result = -1;
    gy::Settings cfg;
    cfg.period = 1ms;
    cfg.hardware = true;
    int calls=0;
    bool queued=false;
    CHECK(gy::run_loop(mock,box,cfg,[&] {
      ++calls;
      if (calls==3) box.receive({.4,0,0});
      if (mock.stops && !queued) {
        box.receive({.6,0,0});
        CHECK(!box.request_reset());
        box.receive({});
        queued=box.request_reset();
        CHECK(queued && mock.moves==1);
        mock.move_result=0;
      }
      if (calls==13) box.receive({.25,0,0});
      return calls<=14;
    }));
    CHECK(queued && mock.moves==2 && mock.stops==2 && mock.vm==.25);
    std::puts("PASS fault lock, explicit reset and no replay");
  }
  {
    gy::TraceQueue q;
    gy::TimedEvent e;
    CHECK(!q.pop(e));
    for (int i=0;i<1000;++i) q.record({gy::Action::move_result,State::active,1,i});
    int received=0;
    while (q.pop(e)) { CHECK(e.data.rc==received && e.wall_ns>0); ++received; }
    CHECK(received>0 && q.dropped()>0 && received+q.dropped()==1000);
    q.record({gy::Action::stop_result,State::zero,1,-1});
    CHECK(q.pop(e) && e.data.rc==-1);
    CHECK(!q.pop(e));
    std::puts("PASS bounded trace FIFO, drop count, recovery");
  }
  CHECK(gy::Settings{}.timeout == 450ms);
  {
    gy::Mailbox box;
    Fake fake;
    int polls = 0;
    gy::Settings s;
    s.hardware = true;
    s.period = 1ms;
    s.timeout = 500ms;
    CHECK(gy::run_loop(fake, box, s, [&] {
      ++polls;
      if (polls == 3) box.receive({.2,0,0});
      return polls <= 4;
    }));
    CHECK(fake.moves == 1 && fake.stops == 1);
    fake.control = 0;
    box.receive({.2,0,0});
    CHECK(!gy::run_loop(fake, box, s, [] { return true; }));
    CHECK(fake.moves == 1 && fake.stops == 1);
  }
  std::puts("PASS worker shutdown");
#endif
}
