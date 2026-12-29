// In-memory trace tests. No ROS, serial writes, network or wall clock.
#include "approval.hpp"
#include "session.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace moveit_guard::continuous;
using moveit_guard::Time;
using moveit_guard::Command;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)

namespace {
constexpr int64_t ms = 1000000;
constexpr double pi = 3.141592653589793;
const Binding sources{Goal{1}, Gid(24, 's'), {Gid(16, 'r'), Gid(16, 'w'),
                      Gid(16, 'i'), Gid(16, 'o')}, Gid(16, 'l'), Gid(16, 'n')};
bool zero(Command out) { return !out.linear && !out.angular; }

const LegPlan planned{sources.goal, Goal{2}, "synthetic_revision", 4.5};
struct Trial {
  Trial() = default;
  explicit Trial(const LegPlan & leg) : plan(leg), guard(sources, leg) {}
  std::optional<LegPlan> plan;
  Session guard{sources};
  Time now{2000*ms, 1000000*ms};
  int64_t ack_at = 0;
  double x = 0, yaw = 0;
  std::array<int32_t,2> ticks{}, velocity{};
  Input next(double v = 0, double w = 0) const {
    Input in;
    if (plan) in.plan = PlanSample{plan->goal_id, plan->plan_id, plan->revision,
                                  now.mono-ms, std::max(0., plan->planned_m-x)};
    in.sources = sources;
    in.publishers = 1;
    in.active = in.unique_sensors = in.watchdog_ok = true;
    in.interlocks_ok = in.clearance_ok = in.localized = true;
    in.board_ok = in.torque_on = in.buttons_clear = in.telemetry_ok = true;
    in.voltage_cv = 1200;
    in.ack = guard.sequence();
    in.ack_at = ack_at;
    const auto stamp = now.wall - ms;
    in.sample = Sample{now.mono-ms, static_cast<uint32_t>(now.mono/ms),
                      stamp, stamp, stamp, ticks, velocity, x, 0, yaw};
    in.scan = Scan{stamp, true, 0};
    in.command = Twist{sources.goal, sources.sender, sources.navigator, stamp, v, w};
    return in;
  }
  Command cycle(const Input & in) {
    auto out = guard.step(now, in);
    ack_at = now.mono + ms;
    now.mono += 50*ms;
    now.wall += 50*ms;
    x += .0005*out.linear;
    yaw = std::remainder(yaw + .0005*out.angular, 2*pi);
    for (int i=0; i<2; ++i) {
      velocity[i] = 12*out.linear + (i ? 2 : -2)*out.angular;
      ticks[i] += velocity[i];
    }
    return out;
  }
  Input approve() const {
    Input in = next();
    in.manual = Approval{sources.goal, now.mono-ms, plan ? plan->plan_id : Goal{}};
    return in;
  }
  void zeros(int count) {
    for (int i=0; i<count; ++i) CHECK(zero(cycle(next())));
  }
  void ready() {
    zeros(5);
    CHECK(zero(cycle(approve())));
    CHECK(guard.state() == State::approved);
    zeros(1);
    CHECK(guard.state() == State::ready);
  }
  void start() {
    ready();
    CHECK(cycle(next(.02)).linear == 2);
  }
  void ended(Reason r) {
    CHECK(guard.state() == State::ended && guard.reason() == r);
    zeros(6);
    CHECK(zero(cycle(approve())));
    CHECK(zero(cycle(next(.02))));
    CHECK(guard.state() == State::ended && guard.reason() == r);
  }
};

void valid_trace() {
  Trial t;
  t.start();
  // Each command differs, including alternating curvature across zero.
  for (int i=0; i<680; ++i) {
    auto in=t.next(i%2 ? .02 : .03, i%2 ? .05 : -.04);
    if (i%2) in.scan.reset();  // 10 Hz laser, 20 Hz feedback
    const auto c=t.cycle(in);
    CHECK(c.linear == (i%2 ? 2 : 3) && c.angular == (i%2 ? 5 : -4));
  }
  CHECK(t.guard.state()==State::driving);
  CHECK(std::abs(t.x-.851)<1e-9);  // input integration only, not position truth
  t.zeros(1);
  t.ended(Reason::stop);
  // Independent second attempt crosses +/- pi; distance/angle remain cumulative.
  Trial u;
  u.start();
  for (int i=0;i<630;++i) CHECK(u.cycle(u.next(0,.1)).angular == 10);
  for (int i=0;i<560;++i) CHECK(u.cycle(u.next(.03)).linear == 3);
  for (int i=0;i<630;++i) CHECK(u.cycle(u.next(0,.1)).angular == 10);
  u.zeros(1);
  u.ended(Reason::stop);
}

void approval_window() {
  // A board review may consume several fresh zero cycles. This is only the
  // host half: no feedback or board authorization is inferred from a delay.
  for (int waits : {5, 13, 14}) {
    Trial t(planned);
    LegApproval gate(planned);
    t.zeros(5);
    CHECK(!gate.granted());
    auto request=t.approve();
    gate.check(request,t.now.mono,false);
    CHECK(zero(t.cycle(request)) && gate.granted());
    t.zeros(waits);
    auto out=t.cycle(t.next(.02));
    if (waits==14) {  // 15 * 50 ms + 1 ms since the request
      CHECK(zero(out));
      t.ended(Reason::timeout);
    } else {
      CHECK(out.linear==2);
    }
    gate.check(Input{},t.now.mono,true);
    CHECK(!gate.granted());
  }
}

void approvals() {
  { Session empty({}); CHECK(zero(empty.step({1,1}, {}))); CHECK(empty.state()==State::ended); }
  { Trial t; t.zeros(5); CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::approval); }
  { Trial t; t.zeros(4); CHECK(zero(t.cycle(t.approve()))); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); auto p=t.approve(); p.manual->requested-=100*ms;
    CHECK(zero(t.cycle(p))); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); auto p=t.approve(); p.manual->goal[0]++;
    CHECK(zero(t.cycle(p))); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); CHECK(zero(t.cycle(t.approve())));
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); CHECK(zero(t.cycle(t.approve())));
    t.zeros(16); t.ended(Reason::timeout); }
  { Trial t; t.zeros(4); auto in=t.next(); in.sample->ticks[0]=3;
    CHECK(zero(t.cycle(in))); t.ended(Reason::sensor); }
  { Trial t; t.zeros(1); auto in=t.next(); in.sample->read_at=t.ack_at;
    CHECK(zero(t.cycle(in))); t.ended(Reason::sensor); }
}

template<class Mutation> void veto(Mutation change, Reason r) {
  Trial t;
  t.start();
  auto in=t.next(.03, .07);
  change(in);
  CHECK(zero(t.cycle(in)));
  t.ended(r);
}
void vetoes() {
  veto([](Input& i){ i.active=false; }, Reason::identity);
  veto([](Input& i){ i.publishers=2; }, Reason::identity);
  veto([](Input& i){ i.unique_sensors=false; }, Reason::identity);
  veto([](Input& i){ i.sources.goal[0]++; }, Reason::identity);
  veto([](Input& i){ i.sources.navigator[0]++; }, Reason::identity);
  veto([](Input& i){ i.command->navigator[0]++; }, Reason::identity);
  veto([](Input& i){ i.sources.navigator[0]++; i.command->navigator[0]++; }, Reason::identity);
  veto([](Input& i){ i.sources.sensors[2][3]++; }, Reason::identity);
  veto([](Input& i){ i.sources.laser[7]++; }, Reason::identity);
  veto([](Input& i){ i.command->sender[23]++; }, Reason::identity);
  veto([](Input& i){ i.command->goal[15]++; }, Reason::identity);
  veto([](Input& i){ i.watchdog_ok=false; }, Reason::watchdog);
  veto([](Input& i){ i.interlocks_ok=false; }, Reason::interlock);
  veto([](Input& i){ i.localized=false; }, Reason::interlock);
  veto([](Input& i){ i.torque_on=false; }, Reason::interlock);
  veto([](Input& i){ i.board_ok=false; }, Reason::interlock);
  veto([](Input& i){ i.voltage_cv=1119; }, Reason::interlock);
  veto([](Input& i){ i.voltage_cv=1301; }, Reason::interlock);
  veto([](Input& i){ i.buttons_clear=false; }, Reason::interlock);
  veto([](Input& i){ i.clearance_ok=false; }, Reason::obstacle);
  veto([](Input& i){ i.scan->coverage_ok=false; }, Reason::obstacle);
  veto([](Input& i){ i.scan->raw_near_hits=1; }, Reason::obstacle);
  veto([](Input& i){ i.scan->raw_near_hits=i.scan->post_candidates=1; }, Reason::post_unverified);
  veto([](Input& i){ i.scan->raw_near_hits=2; i.scan->post_candidates=1; }, Reason::obstacle);
  veto([](Input& i){ i.scan->post_candidates=1; }, Reason::sensor);
  veto([](Input& i){ i.ack--; }, Reason::ack);
  veto([](Input& i){ i.ack_at=0; }, Reason::ack);
  veto([](Input& i){ i.telemetry_ok=false; }, Reason::sensor);
  veto([](Input& i){ i.sample->board_ms-=50; }, Reason::sensor);
  veto([](Input& i){ i.sample->board_ms+=130; }, Reason::sensor);
  veto([](Input& i){ i.sample->read_at-=179*ms; }, Reason::sensor);
  veto([](Input& i){ i.sample->imu_stamp--; }, Reason::sensor);
  veto([](Input& i){ i.sample->odom_stamp++; }, Reason::sensor);
  veto([](Input& i){ i.sample->x=std::numeric_limits<double>::infinity(); }, Reason::sensor);
  veto([](Input& i){ i.sample->y=std::numeric_limits<double>::quiet_NaN(); }, Reason::sensor);
  veto([](Input& i){ i.sample->yaw=std::numeric_limits<double>::quiet_NaN(); }, Reason::sensor);
  veto([](Input& i){ i.scan->stamp-=50*ms; }, Reason::sensor);
  veto([](Input& i){ i.command->linear=.031; }, Reason::command);
  veto([](Input& i){ i.command->linear=-.01; }, Reason::command);
  veto([](Input& i){ i.command->angular=-.101; }, Reason::command);
  veto([](Input& i){ i.command->angular_x=.02; }, Reason::command);
  veto([](Input& i){ i.command->angular=.009; }, Reason::command);
  veto([](Input& i){ i.command->linear=std::numeric_limits<double>::quiet_NaN(); },
       Reason::command);
  veto([](Input& i){ i.command->angular=std::numeric_limits<double>::infinity(); },
       Reason::command);
  veto([](Input& i){ i.command->stamp-=50*ms; }, Reason::command);
  veto([](Input& i){ i.command->stamp+=ms+1; }, Reason::command);
  veto([](Input& i){ i.manual=Approval{sources.goal,1}; }, Reason::approval);
}
void expiration() {
  for (int fault=0; fault<5; ++fault) {
    Trial t; t.start();
    for(int i=0;i<9;++i) {
      auto in=t.next(.02, i%2 ? .03 : -.03);
      if (fault==0) in.sample->velocity={};
      if (fault==1) in.sample->ticks={};
      if (fault==2) in.sample->velocity[1]=0;
      if (fault==3) in.sample->ticks[0]=(i%2 ? 1 : -1);
      if (fault==4) {
        in.sample->velocity[1]*=-1;
        in.sample->ticks[1]*=-1;
      }
      CHECK(t.cycle(in).linear==2);
    }
    // A recovery at exactly 500 ms must not erase either fault.
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::stall);
  }
  { Trial t; t.start(); t.now.mono+=50*ms; t.now.wall+=50*ms;
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::watchdog); }
  { Trial t; t.start(); t.now.wall+=31*ms;
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::clock); }
  { Trial t; t.start();
    for(int i=0;i<3;++i) { auto in=t.next(); in.command.reset();
      CHECK(t.cycle(in).linear==2); }
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::timeout); }
  { Trial t; t.start();
    for(int i=0;i<3;++i) { auto in=t.next(.02); in.sample.reset(); CHECK(t.cycle(in).linear==2); }
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::sensor); }
  { Trial t; t.start();
    for(int i=0;i<9;++i) { auto in=t.next(.02); in.scan.reset(); CHECK(t.cycle(in).linear==2); }
    CHECK(zero(t.cycle(t.next(.02)))); t.ended(Reason::sensor); }
}
void tight_turns() {
  // Model nearest register feedback, not actual motor firmware. The inner
  // wheel at .01 m/s and +/- .07 rad/s moves only .000045 m/s in this model.
  for (double w : {-.08, -.07, -.06, .06, .07, .08}) {
    Trial t;
    t.ready();
    const bool unresolved = std::abs(w) == .07;
    CHECK(t.cycle(t.next(.01, w)).linear == 1);
    for (int frame=1; frame<=10; ++frame) {
      auto in=t.next(.01, w);
      for (int i=0; i<2; ++i) {
        const double speed=.01 + (i ? .1435 : -.1435)*w;
        const auto reg=std::lround(speed / (.229 * .0034557519189487725));
        in.sample->velocity[i]=reg;
        in.sample->ticks[i]=std::lround(reg*.229/60.*4096.*.05*frame);
      }
      auto out=t.cycle(in);
      if (unresolved && frame==10) {
        CHECK(zero(out));
        t.ended(Reason::stall);
      } else {
        CHECK(out.linear==1 && out.angular==static_cast<int>(w*100));
      }
    }
  }
}

void budgets() {
  { Trial t; t.start();
    for(int i=0;i<650 && t.guard.state()==State::driving;++i) {
      auto in=t.next(.03); in.sample->x=0; t.cycle(in); }
    t.ended(Reason::distance); }
  { Trial t; t.start();
    for(int i=0;i<500 && t.guard.state()==State::driving;++i) {
      auto in=t.next(.01); in.sample->x=i%2 ? .003 : 0; t.cycle(in); }
    t.ended(Reason::distance); }
  { Trial t; t.start();
    for(int i=0;i<1500 && t.guard.state()==State::driving;++i) {
      auto in=t.next(0, i%2 ? .10 : -.10); in.sample->yaw=0; t.cycle(in); }
    t.ended(Reason::turn); }
  { Trial t; t.start();
    for(int i=0;i<1000 && t.guard.state()==State::driving;++i) {
      auto in=t.next(0,.01); in.sample->yaw=i%2 ? .01 : 0; t.cycle(in); }
    t.ended(Reason::turn); }
  { Trial t; t.start();
    for(int i=0;i<2200 && t.guard.state()==State::driving;++i) t.cycle(t.next(0,.01));
    t.ended(Reason::timeout); }
}
void planned_leg() {
  // The planned variant traverses a synthetic 4.5 m at the original speed
  // cap, with no new approvals at .90 m or 105 s.
  { Trial t(planned);
    t.ready();
    for (int i=0;i<3000;++i) CHECK(t.cycle(t.next(.03)).linear==3);
    CHECK(std::abs(t.x-4.5)<1e-9);
    t.zeros(1);
    t.ended(Reason::stop); }
  { Trial t(planned); t.zeros(5);
    auto in=t.approve(); in.manual->plan_id={};
    CHECK(zero(t.cycle(in))); t.ended(Reason::approval); }
  { Trial t; auto in=t.next();
    in.plan=PlanSample{sources.goal,planned.plan_id,planned.revision,t.now.mono,2.};
    CHECK(zero(t.cycle(in))); t.ended(Reason::plan); }
  { Trial t(planned); auto in=t.next(); in.plan->remaining_m=.6;
    CHECK(zero(t.cycle(in))); t.ended(Reason::plan); }
  for(int bad=0;bad<7;++bad) {
    auto invalid=planned;
    if (bad==0) invalid.goal_id[0]++;
    if (bad==1) invalid.plan_id={};
    if (bad==2) invalid.planned_m=5.001;
    if (bad==3) invalid.planned_m=.16;
    if (bad==4) invalid.revision="";
    if (bad==5) invalid.revision="wrong revision";
    if (bad==6) invalid.planned_m=std::numeric_limits<double>::quiet_NaN();
    Trial t(invalid); t.ended(Reason::plan);
  }
  for(int bad=0;bad<10;++bad) {
    Trial t(planned); t.start();
    auto in=t.next(.03);
    if (bad==0) in.plan.reset();
    if (bad==1) in.plan->goal_id[1]++;
    if (bad==2) in.plan->plan_id[1]++;
    if (bad==3) in.plan->revision+="_other";
    if (bad==4) in.plan->remaining_m=-1.;
    if (bad==5) in.plan->remaining_m=std::numeric_limits<double>::infinity();
    if (bad==6) in.plan->stamp=t.now.mono+1;
    if (bad==7) in.plan->stamp=t.now.mono-180*ms;
    if (bad==8) in.plan->stamp-=51*ms;
    if (bad==9) in.plan->stamp-=50*ms;  // changed data with replayed stamp
    CHECK(zero(t.cycle(in))); t.ended(Reason::plan);
  }
  // A new observation cannot mask an already expired plan lease.
  { Trial t(planned); t.start();
    const auto stamp=t.now.mono-51*ms;
    for (int i=0;i<3;++i) {
      auto in=t.next(.03); in.plan->stamp=stamp+(i+1)*ms;
      CHECK(t.cycle(in).linear==3);
    }
    CHECK(zero(t.cycle(t.next(.03)))); t.ended(Reason::plan); }
  // In-budget replans never reset the initial distance / time allowance.
  for (bool issued : {true,false}) {
    Trial t(planned); t.start();
    for (int i=0;i<200;++i) {
      auto in=t.next(.03);
      if (issued) in.sample->x=0.;
      CHECK(t.cycle(in).linear==3);
    }
    auto in=t.next(.03);
    if (issued) in.sample->x=0.;
    else in.sample->x+=.1;
    in.plan->remaining_m=issued ? 4.647 : 4.547;
    CHECK(zero(t.cycle(in))); t.ended(Reason::distance);
  }
  { Trial t(planned); t.start();
    for (int i=0;i<1900 && t.guard.state()==State::driving;++i)
      t.cycle(t.next(0,.01));
    CHECK(t.now.mono<94000*ms);  // insufficient remaining time to finish
    t.ended(Reason::timeout); }
  { Trial t(planned); t.start();
    for (int i=0;i<1400 && t.guard.state()==State::driving;++i)
      t.cycle(t.next(0,.10));
    t.ended(Reason::turn); }
}
void original_v5() {
  moveit_guard::Watchdog guard;
  Time t{1000*ms,1000*ms};
  const auto tick=[&](double v){
    guard.receive(t,t.wall,"v5",v,0);
    const auto out=guard.output(t);
    t.mono+=50*ms; t.wall+=50*ms;
    return out;
  };
  for (int i=0;i<3;++i) CHECK(zero(tick(0)));
  CHECK(guard.approve(t,t.mono));
  CHECK(zero(tick(0))); CHECK(zero(tick(0)));
  for(int i=0;i<20;++i) CHECK(tick(.02).linear==2);
  CHECK(zero(tick(.02)));
}
}  // namespace

int main() {
  {
    const Trial trial(planned);
    const auto now=trial.now.mono;
    auto rejects=[&](LegApproval & gate, const Input & in){
      try { gate.check(in,now,false); }
      catch (const std::invalid_argument &) { return true; }
      return false;
    };
    LegApproval once(planned);
    once.check(trial.approve(),now,false);
    CHECK(rejects(once,trial.approve()));
    CHECK(!once.granted());
    LegApproval revoked(planned);
    revoked.check(Input{},now,true);
    CHECK(rejects(revoked,trial.approve()));
    for (int i=0;i<5;++i) {
      auto in=trial.approve();
      if (i==0) in.manual->requested=now-100*ms;
      if (i==1) in.manual->goal=Goal{9};
      if (i==2) in.manual->plan_id=Goal{9};
      if (i==3) in.scan->raw_near_hits=1;
      if (i==4) in.sample->velocity[1]=1;
      LegApproval gate(planned);
      CHECK(rejects(gate,in));
      CHECK(rejects(gate,trial.approve()));
    }
  }
  valid_trace(); approval_window(); approvals(); vetoes(); expiration(); tight_turns(); budgets(); planned_leg(); original_v5();
  std::cout << "In-memory checks passed: controlled updates, independent loss and "
               "budget checks, latched rejection, original v5 one-second cap.\n";
}
