// Exercise the same synchronous selection boundary without opening any device.
#include "driver_cycle.hpp"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

using namespace moveit_guard::continuous;
using moveit_guard::Time;
using moveit_guard::Command;

namespace {
constexpr int64_t ms = 1000000;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (false)
const Binding binding{Goal{17}, Gid(16, 'v'),
  {Gid(16, 'r'), Gid(16, 'j'), Gid(16, 'i'), Gid(16, 'o')}, Gid(16, 'l'), Gid(16, 'n')};

struct TestPort {
  std::atomic<bool> guard_fault{false};
  std::vector<Command> sent;
  Time now{5000*ms, 9000*ms};
  bool lost = false;
  int64_t wait = 0, send_time = ms, wall_jump = 0;
  DriverCycle * revoke_in_flight = nullptr;
  void advance(int64_t dt) { now.mono += dt; now.wall += dt; }

  template<class Choose>
  bool write_guarded(Choose choose) {
    uint8_t data[24];
    std::memset(data, 0xff, sizeof(data));
    advance(wait);
    choose(data);
    Command c{};
    std::memcpy(&c.linear, data, 4);
    std::memcpy(&c.angular, data+20, 4);
    for (int i=4; i<20; ++i) CHECK(!data[i]);
    // Emulate cancellation after selection but before the serial handoff.
    if (revoke_in_flight) revoke_in_flight->revoke();
    sent.push_back(c);
    advance(send_time);
    now.wall += wall_jump;
    return !lost;
  }
};
const LegPlan planned{binding.goal, Goal{8}, "synthetic_revision", 4.5};
struct Trial {
  explicit Trial(const LegPlan & plan) : bound(binding), leg(plan), driver(bound, plan) {}
  explicit Trial(const Binding & sources = binding) : bound(sources), driver(bound) {}
  const Binding bound;
  const std::optional<LegPlan> leg;
  TestPort port;
  DriverCycle driver;
  bool f75=false;
  Input input(double v = 0) {
    Input in;
    in.sources = bound;
    in.publishers = 1;
    in.active = in.unique_sensors = in.watchdog_ok = true;
    in.interlocks_ok = in.clearance_ok = in.localized = true;
    in.telemetry_ok = in.torque_on = in.buttons_clear = in.board_ok = true;
    in.voltage_cv = 1200;
    auto now = port.now;
    if (f75) in.field=FieldTimes{now.mono-110*ms,now.mono-2*ms};
    const auto stamp = now.wall-ms;
    if (leg) in.plan=PlanSample{bound.goal,leg->plan_id,leg->revision,now.mono-ms,
                               leg->planned_m};
    const bool stopped = driver.state()!=State::driving;
    const int tick = stopped ? 0 : static_cast<int>(port.sent.size());
    in.sample = Sample{now.mono-ms, static_cast<uint32_t>(now.mono/ms),
                       stamp,stamp,stamp,{tick,tick},{!stopped,!stopped},0.,0.,0.};
    in.scan = Scan{stamp,true,0};
    in.command = Twist{bound.goal,bound.sender,bound.navigator,stamp,v};
    in.ack = 999; in.ack_at = -9;  // untrusted producer cannot supply acknowledgements
    return in;
  }
  bool step(Input in) {
    bool ok = driver.poll(port, [&] {return in;}, [&] {return port.now;});
    port.advance(49*ms);
    return ok;
  }
  void start() {
    for(int i=0;i<5;++i) CHECK(step(input()));
    auto in = input();
    in.manual = Approval{bound.goal,port.now.mono-ms,leg ? leg->plan_id : Goal{}};
    CHECK(step(in));
    CHECK(step(input()));
    CHECK(step(input(.02)));
    CHECK(port.sent.back().linear == 2);
  }
  Input silence() {
    auto in = input();
    in.command.reset();
    in.active = false;
    return in;
  }
  StopReport report() const { return driver.stop_report(port.now); }
  void drain(int n) {
    for (int i=0; i<n; ++i) {
      CHECK(!step(silence()));
      CHECK(!port.sent.back().linear && !port.sent.back().angular);
    }
  }
  void locked() {
    CHECK(driver.state()==State::ended);
    CHECK(!port.sent.back().linear && !port.sent.back().angular);
    CHECK(!step(input(.02)));
    CHECK(!port.sent.back().linear);
  }
};

StopReport clean_stop(Trial & t) {
  t.start();
  CHECK(t.report().state == StopState::pending);
  CHECK(t.driver.can_heartbeat(t.port.now));
  t.driver.revoke();
  CHECK(!t.driver.can_heartbeat(t.port.now));
  for (int i=0; i<4; ++i) {
    t.drain(1);
    CHECK(t.driver.can_heartbeat(t.port.now));
    CHECK(t.report().state == StopState::pending);
    CHECK(t.report().zero_ack_at == 5401*ms);
  }
  t.drain(1);
  const auto report = t.report();
  CHECK(report.state == StopState::confirmed);
  CHECK(report.goal == t.bound.goal && report.navigator == t.bound.navigator);
  CHECK(report.zero_ack_at == 5401*ms && report.last_read_at == 5599*ms);
  CHECK(report.checked_at == 5601*ms);
  return report;
}

void field_lifetimes() {
  // No fresh group can replace an expired one, including during an ACK.
  for (bool before_selection : {false,true}) {
    Trial t(planned); t.f75=true; t.start();
    CHECK(t.driver.can_heartbeat(t.port.now));
    if (before_selection) {
      t.port.advance(20*ms);
      CHECK(!t.driver.can_heartbeat(t.port.now));
    } else t.port.send_time=20*ms;
    CHECK(!t.step(t.input(.02)));
    CHECK(t.driver.reason()==Reason::timeout);
    CHECK(!t.port.sent.back().linear);
  }
  for (bool source : {false,true}) {
    Trial t; t.f75=true;
    auto in=t.input();
    if (source) in.field->source_ns=t.port.now.mono-179*ms;
    else in.field->decision_ns=t.port.now.mono-99*ms;
    CHECK(!t.step(in)); // valid at selection, expired at the 1 ms ACK
    CHECK(t.port.guard_fault && !t.driver.can_heartbeat(t.port.now));
  }
  for (int bad=0;bad<4;++bad) {
    Trial t; t.f75=true;
    auto previous=t.input();
    CHECK(t.step(previous));
    auto next=t.input();
    if (bad==0) next.field.reset();
    if (bad==1) next.field=previous.field;
    if (bad==2) next.field->source_ns=previous.field->source_ns-1;
    if (bad==3) next.field->decision_ns=next.sample->read_at+1;
    CHECK(!t.step(next));
    CHECK(t.driver.reason()==Reason::timeout);
  }
  Trial t; t.f75=true;
  auto frame=t.input();
  CHECK(t.step(frame));
  t.driver.revoke();
  frame.sample.reset(); frame.scan.reset(); frame.command.reset(); frame.active=false;
  CHECK(!t.driver.poll(t.port,[&]{return frame;},[&]{return t.port.now;}));
  CHECK(t.driver.reason()==Reason::stop && t.report().zero_ack_at>0);
  t.port.advance(19*ms);
  CHECK(t.report().state==StopState::fault); // revoke never renewed the proof
}

void expired_before_next_poll() {
  // Virtual elapsed times from the PTY failures. Match the comparison
  // point in #68: age of the previous accepted write, not serial RTT.
  for (int age_ms : {100, 118, 150, 369, 582}) {
    Trial t(planned);
    t.start();
    const auto ack = t.report().checked_at;
    t.port.advance(ack + age_ms*ms - t.port.now.mono);
    CHECK(t.report().checked_at == ack);
    CHECK(t.report().state == StopState::fault);
    CHECK(!t.driver.can_heartbeat(t.port.now));
    CHECK(!t.step(t.input(.02)));
    t.locked();
  }
  { Trial t; t.start();
    for (int i=0; i<2; ++i) {
      auto in=t.input(); in.command.reset(); CHECK(t.step(in));
    }
    // Command age 200 ms, last poll 99 ms. Never report a healthy lease.
    t.port.advance(49*ms);
    CHECK(!t.driver.can_heartbeat(t.port.now) && t.report().state==StopState::fault);
    CHECK(!t.step(t.input(.02))); t.locked(); }
  { Trial t(planned); t.start();
    const auto stamp=t.port.now.mono-50*ms;
    for (int i=0; i<2; ++i) {
      auto in=t.input(.03); in.plan->stamp=stamp+i*ms;
      CHECK(t.step(in));
    }
    // Plan age 180 ms, last poll 81 ms.
    t.port.advance(31*ms);
    CHECK(!t.driver.can_heartbeat(t.port.now) && t.report().state==StopState::fault);
    CHECK(!t.step(t.input(.02))); t.locked(); }
}

void planned_leg_writes() {
  { Trial t(planned); t.start();
    for (int i=0; i<3000; ++i) {
      auto in=t.input(.03);
      in.plan->remaining_m=std::max(0.,planned.planned_m-i*.0015);
      CHECK(t.step(in));
      CHECK(t.port.sent.back().linear==3);
    }
    t.driver.revoke();
    t.drain(5);
    CHECK(t.report().state==StopState::confirmed); }
  { Trial t(planned); t.start();
    auto in=t.input(.03); in.plan->remaining_m=4.949;
    CHECK(!t.step(in)); t.locked();
    CHECK(t.driver.reason()==Reason::distance); }
  // The old observation was 149 ms old at selection. Even a fresh plan
  // must not hide an expired lease while the prior command could still run.
  for (bool revoke : {false, true}) {
    Trial t(planned); t.start();
    const auto stamp=t.port.now.mono-51*ms;
    for (int i=0; i<2; ++i) {
      auto in=t.input(.03); in.plan->stamp=stamp+(i+1)*ms;
      CHECK(t.step(in));
    }
    t.port.send_time=31*ms;
    if (revoke) t.driver.revoke();
    CHECK(!t.step(revoke ? t.silence() : t.input(.03)));
    CHECK(t.port.guard_fault && t.driver.reason()==Reason::plan);
    CHECK(t.report().state==StopState::fault);
    t.locked();
  }
}
void previous_command_must_survive_write() {
  enum class Next { revoke, zero, replace };
  struct Timing { int write_ms, wall_jump_ms; bool expired; };
  for (auto next : {Next::revoke, Next::zero, Next::replace}) {
    for (auto timing : {Timing{48,0,false}, Timing{49,0,true}, Timing{50,0,true},
                        Timing{48,1,true}, Timing{49,-1,true}}) {
      Trial t; t.start();
      for (int i=0; i<2; ++i) {
        auto in=t.input(); in.command.reset(); CHECK(t.step(in));
      }
      // Old command is 151 ms old. Either clock alone may reach 200 ms
      // during a write whose ACK gap is still strictly below 100 ms.
      t.port.send_time=timing.write_ms*ms;
      t.port.wall_jump=timing.wall_jump_ms*ms;
      if (next==Next::revoke) t.driver.revoke();
      const bool ok=t.step(next==Next::revoke ? t.silence() :
                           t.input(next==Next::zero ? 0 : .03));
      CHECK(ok==(next==Next::replace && !timing.expired));
      t.port.send_time=ms; t.port.wall_jump=0;
      t.driver.revoke();
      t.drain(5);
      if (timing.expired) {
        CHECK(t.report().state==StopState::fault && !t.report().zero_ack_at);
        CHECK(t.driver.reason()==Reason::timeout);
      } else CHECK(t.report().state==StopState::confirmed);
    }
  }
}

void stalled_wheel_during_zero_write() {
  for (int delay : {49,50}) {
    Trial t; t.start();
    for (int i=0; i<8; ++i) {
      auto in=t.input(.02);
      in.sample->velocity[1]=0; in.sample->ticks[1]=0;
      CHECK(t.step(in));
    }
    // Right wheel has no motion feedback after 450 ms. Zero must be
    // acknowledged before its 500 ms deadline, even after revocation.
    t.driver.revoke(); t.port.send_time=delay*ms;
    t.drain(1); t.port.send_time=ms; t.drain(4);
    if (delay==49) CHECK(t.report().state==StopState::confirmed);
    else {
      CHECK(t.report().state==StopState::fault && !t.report().zero_ack_at);
      CHECK(t.driver.reason()==Reason::stall);
    }
  }
}

void stop_tests() {
  previous_command_must_survive_write();
  stalled_wheel_during_zero_write();
  { Trial t; clean_stop(t);
    t.drain(5); CHECK(t.report().state == StopState::confirmed);
    t.port.advance(50*ms);  // exactly 100 ms since the last decision
    CHECK(t.report().state == StopState::fault);
    t.drain(5); CHECK(t.report().state == StopState::fault); }
  { Trial t; clean_stop(t);
    // Independent ticks with no fresh feedback cannot renew a report.
    for (int i=0; i<2; ++i) {
      auto in=t.silence(); in.sample.reset();
      CHECK(!t.step(in));
    }
    t.port.advance(28*ms);
    CHECK(t.report().state == StopState::confirmed);  // 179 ms
    t.port.advance(ms); CHECK(t.report().state == StopState::fault);
    t.drain(1); CHECK(t.report().state == StopState::fault); }
  { Trial t; clean_stop(t);
    for (int i=0; i<8; ++i) {
      auto in=t.silence(); in.scan.reset();
      CHECK(!t.step(in));
    }
    CHECK(t.report().state == StopState::confirmed);
    auto in=t.silence(); in.scan.reset();
    CHECK(!t.step(in)); CHECK(t.report().state == StopState::fault); }
  { Trial t; t.start();
    CHECK(!t.step(t.input()));  // explicit zero is also a one-way stop
    t.drain(4); CHECK(t.report().state == StopState::confirmed); }
  { Trial t; t.start(); t.driver.revoke();
    t.drain(1);
    auto late = t.silence(); late.sample->read_at=t.report().zero_ack_at;
    CHECK(!t.step(late));  // began before zero was confirmed
    t.drain(3); CHECK(t.report().state == StopState::pending);
    t.drain(1); CHECK(t.report().state == StopState::confirmed); }
  { Trial t; t.start(); t.driver.revoke(); t.drain(4);
    auto in=t.silence(); in.sample->velocity[0]=1;
    CHECK(!t.step(in)); t.drain(3); CHECK(t.report().state == StopState::pending);
    t.drain(1); CHECK(t.report().state == StopState::confirmed); }
  { Trial t; t.start(); t.driver.revoke(); t.drain(1);
    for (int i=0; i<4; ++i) {
      auto in=t.silence(); in.sample->ticks[1]=i;
      CHECK(!t.step(in));
    }
    CHECK(t.report().state == StopState::pending); }
  { Trial t; t.start(); t.driver.revoke(); t.port.lost=true;
    t.drain(1); t.port.lost=false; t.drain(5);
    CHECK(!t.report().zero_ack_at && t.report().state == StopState::fault); }
  { Trial t; t.start(); t.port.revoke_in_flight=&t.driver;
    const auto i = t.port.sent.size();
    CHECK(!t.step(t.input(.03))); CHECK(t.port.guard_fault);
    // One in-flight write can still cross revoke. The very next attempt
    // must be zero. It cannot establish a confirmed stop.
    CHECK(t.port.sent.size()==i+2 && t.port.sent[i].linear==3);
    CHECK(t.port.sent[i+1].linear==0 && !t.report().zero_ack_at);
    t.locked();
    CHECK(t.report().state == StopState::fault); }
  { Trial t; t.start(); auto in=t.input(.02); in.scan->raw_near_hits=1;
    CHECK(!t.step(in)); t.drain(5); CHECK(t.report().state == StopState::fault); }

  { Trial t; t.start();
    // Command expiry and revoke on the same tick cannot create a clean stop.
    for (int i=0; i<3; ++i) {
      auto in=t.input(.02); in.command.reset(); CHECK(t.step(in));
    }
    t.driver.revoke(); t.drain(5);
    CHECK(t.report().state == StopState::fault); }
  { Trial t; t.start(); auto in=t.input(); in.sample->x=.91;
    CHECK(!t.step(in)); t.drain(5);
    CHECK(t.report().state == StopState::fault); }
  { Trial t; clean_stop(t);
    auto in=t.silence(); in.sample->x=.91;
    CHECK(!t.step(in)); CHECK(t.report().state == StopState::fault); }
  for (int fault=0; fault<9; ++fault) {
    Trial t; clean_stop(t);
    auto in=t.silence();
    if (fault==0) in.command=t.input(.01).command;
    if (fault==1) in.command=t.input().command;
    if (fault==2) in.sources.goal[0]++;
    if (fault==3) in.sources.navigator[0]++;
    if (fault==4) in.sample->velocity[1]++;
    if (fault==5) in.sample->ticks[0]+=3;
    if (fault==6) in.sample->board_ms-=50;
    if (fault==7) in.watchdog_ok=false;
    if (fault==8) in.manual=Approval{binding.goal,t.port.now.mono-ms};
    CHECK(!t.step(in)); t.drain(5);
    CHECK(t.report().state == StopState::fault);
  }
}

// Synthetic exchange for the server-side BENCH. Never accepts a device path.
std::string decode(const std::string & hex) {
  const std::string digits="0123456789abcdef";
  CHECK((hex.size()==32 || hex.size()==48) &&
        hex.find_first_not_of(digits)==std::string::npos &&
        hex.find_first_not_of('0')!=std::string::npos);
  std::string out;
  for (size_t i=0; i<hex.size(); i+=2)
    out += static_cast<char>(digits.find(hex[i])*16 + digits.find(hex[i+1]));
  return out;
}

template<class Bytes>
std::string encode(const Bytes & bytes) {
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (unsigned char octet : bytes) out << std::setw(2) << unsigned(octet);
  return out.str();
}
}

int main(int argc, char **argv) {
  if (argc != 1) {
    if (argc != 4 || std::string(argv[1]) != "--stop-report") return 2;
    Binding b = binding;
    try {
      const auto goal=decode(argv[2]);
      if (goal.size()!=b.goal.size()) return 2;
      std::copy(goal.begin(), goal.end(), b.goal.begin());
      b.navigator=decode(argv[3]);
    } catch (const std::runtime_error &) { return 2; }
    Trial t(b);
    const auto r=clean_stop(t);
    const char * state = r.state == StopState::confirmed ? "confirmed" :
                         r.state == StopState::pending ? "pending" : "fault";
    std::cout << "{\"goal_id\":\"" << encode(r.goal) << "\",\"status_gid\":\""
              << encode(r.navigator) << "\",\"state\":\"" << state
              << "\",\"zero_ack_at\":" << r.zero_ack_at
              << ",\"last_read_at\":" << r.last_read_at << ",\"checked_at\":" << r.checked_at << "}\n";
    return 0;
  }
  stop_tests();
  field_lifetimes();
  for (bool sparse : {false, true}) {
    Trial t(planned);
    for (int i=1; i<=6; ++i) {
      auto in=t.input();
      if (sparse && i<4) in.command.reset();
      CHECK(t.step(in));
      // Five writes suffice only if three actual commands arrived.
      CHECK(t.driver.armed_input(t.port.now)==(i>=(sparse ? 6 : 5)));
      CHECK(!t.driver.motion_ready(t.port.now));
    }
    if (sparse) t.driver.revoke();
    else {
      auto in=t.input();
      in.manual=Approval{binding.goal,t.port.now.mono-ms,planned.plan_id};
      CHECK(t.step(in));
    }
    CHECK(!t.driver.armed_input(t.port.now));
    CHECK(!t.driver.motion_ready(t.port.now));
    if (!sparse) {
      CHECK(t.step(t.input()));
      CHECK(t.driver.motion_ready(t.port.now));
      t.driver.revoke();
      CHECK(!t.driver.motion_ready(t.port.now));
    }
  }
  expired_before_next_poll();
  planned_leg_writes();
  { Trial t; t.start(); t.port.send_time=50*ms;
    CHECK(t.step(t.input(.03))); CHECK(!t.port.guard_fault); }  // 99 ms ACK gap
  { Trial t; t.start(); t.port.send_time=51*ms;
    // Each write took <100 ms, but acknowledgements are 100 ms apart.
    CHECK(!t.step(t.input(.03))); CHECK(t.port.guard_fault); t.locked();
    CHECK(t.driver.reason() == Reason::ack); }
  { Trial t; t.start(); t.port.wall_jump=31*ms;
    CHECK(!t.step(t.input(.03))); CHECK(t.port.guard_fault); t.locked();
    CHECK(t.driver.reason() == Reason::clock); }

  { Trial t; t.start();
    for(int i=0; i<60; ++i) CHECK(t.step(t.input(i%2 ? .01 : .02)));
    t.driver.revoke(); CHECK(!t.step(t.input(.02))); t.locked(); }
  { Trial t; t.start(); t.port.wait=200*ms;
    CHECK(!t.step(t.input(.03))); t.locked(); }
  { Trial t; t.start(); t.port.lost=true;
    CHECK(!t.step(t.input(.03))); CHECK(t.port.guard_fault); t.locked(); }
  { Trial t; t.start(); t.port.send_time=100*ms;
    CHECK(!t.step(t.input(.03))); CHECK(t.port.guard_fault); t.locked(); }
  { Trial t; t.start();
    // The old command expires during a write shorter than the normal cycle.
    for(int i=0;i<2;++i) { auto in=t.input(); in.command.reset(); CHECK(t.step(in)); }
    auto in=t.input(); in.command.reset(); t.port.send_time=50*ms;
    CHECK(!t.step(in)); CHECK(t.port.guard_fault); t.locked(); }
  { Trial t; t.start();
    CHECK(!t.driver.poll(t.port, []()->Input { throw std::invalid_argument("bad sample"); },
                         [&]{return t.port.now;})); t.locked(); }
  { Trial t; t.start(); auto in=t.input(.02); in.scan->raw_near_hits=1;
    CHECK(!t.step(in)); t.locked(); }
  std::cout << "Guarded transaction tests passed (no hardware).\n";
}
