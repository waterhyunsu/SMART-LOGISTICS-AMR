// No command line or device paths. Only an anonymous PTY created by this test.
#include "session.hpp"
#include <pty.h>
#include <unistd.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace moveit_guard::continuous_pty;
using moveit_guard::Time;

#define CHECK(test) do { if (!(test)) throw std::runtime_error(#test); } while (false)

namespace {
constexpr Velocity curve{.02, .07};

struct Trial {
  // This is an in-test packet, not a device command or a ROS message.
  struct Packet { uint64_t sequence; Velocity output; };
  Session session{7, 42, 66};
  Time now{2000000000, 1000000000000};
  uint64_t count = 0;
  int64_t ack_at = 0;
  int master = -1, slave = -1;
  double x = 0, y = 0, heading = 0;

  Trial() {
    CHECK(openpty(&master, &slave, nullptr, nullptr, nullptr) == 0);
    termios raw{};
    CHECK(tcgetattr(slave, &raw) == 0);
    cfmakeraw(&raw);
    CHECK(tcsetattr(slave, TCSANOW, &raw) == 0);
  }
  ~Trial() { close(slave); close(master); }

  Input next(Velocity v = {}) const {
    Input in{};
    in.goal = 7; in.sender = 42; in.sensor_source = 66;
    in.publishers = 1;
    in.active = in.unique_sensors = in.board_ok = in.imu_ok = in.odom_ok = true;
    in.watchdog_ok = in.interlocks_ok = true;
    in.ack = count;
    in.ack_at = ack_at;
    in.read_at = now.mono-ms;
    in.wheel_stamp = in.imu_stamp = in.odom_stamp = now.wall-ms;
    in.wheels_zero = session.state() != State::driving;
    in.ticks = {static_cast<int32_t>(x*10000), static_cast<int32_t>(x*10000)};
    in.x = x; in.y = y;
    in.scan = Scan{now.wall-ms, true};
    in.command = CommandSample{now.wall, v};
    return in;
  }

  Velocity cycle(const Input & in) {
    Packet tx{count+1, session.step(now, in)}, rx{};
    CHECK(write(slave, &tx, sizeof tx) == sizeof tx);
    CHECK(read(master, &rx, sizeof rx) == sizeof rx);
    CHECK(rx.sequence == tx.sequence);
    CHECK(write(master, &rx.sequence, sizeof rx.sequence) == sizeof rx.sequence);
    CHECK(read(slave, &count, sizeof count) == sizeof count);
    CHECK(count == rx.sequence);
    ack_at = now.mono;
    const auto out = rx.output;
    x += out.linear * .05 * std::cos(heading);
    y += out.linear * .05 * std::sin(heading);
    heading += out.angular * .05;
    now.mono += 50*ms;
    now.wall += 50*ms;
    return out;
  }
  void zeros(int n) {
    for (int i=0; i<n; ++i) CHECK(cycle(next()).zero());
  }
  Input permit() const {
    auto in = next();
    in.manual = Approval{7, now.mono-ms};
    return in;
  }
  void arm() {
    zeros(5);  // first zero, ACK, then four new wheel reads
    CHECK(cycle(permit()).zero());
    CHECK(session.state() == State::approved);
    zeros(1);
    CHECK(session.state() == State::ready);
  }
  void begin() {
    arm();
    CHECK(!cycle(next(curve)).zero());
    CHECK(session.state() == State::driving);
  }
  void ended(Reason expected) {
    CHECK(session.state() == State::ended && session.reason() == expected);
    zeros(6);
    CHECK(cycle(permit()).zero());
    zeros(1);
    CHECK(cycle(next(curve)).zero());
    CHECK(session.state() == State::ended && session.reason() == expected);
  }
};

void approvals() {
  { Trial t; t.zeros(6); CHECK(t.cycle(t.next(curve)).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(4); CHECK(t.cycle(t.permit()).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(1); auto in=t.next(); in.read_at=in.ack_at-1;
    CHECK(t.cycle(in).zero()); t.zeros(3);
    CHECK(t.cycle(t.permit()).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); auto in=t.next(); in.wheels_zero=false;
    CHECK(t.cycle(in).zero()); t.zeros(2);
    CHECK(t.cycle(t.permit()).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); auto p=t.permit(); p.manual->requested -= 100*ms;
    CHECK(t.cycle(p).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); auto p=t.permit(); ++p.manual->goal;
    CHECK(t.cycle(p).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); auto p=t.permit(); p.manual->requested = t.now.mono+1;
    CHECK(t.cycle(p).zero()); t.ended(Reason::approval); }
  { Trial t; t.zeros(5); CHECK(t.cycle(t.permit()).zero());
    CHECK(t.cycle(t.next(curve)).zero()); t.ended(Reason::approval); }
  { Trial t; t.arm(); t.zeros(16); t.ended(Reason::timeout); }
  { Trial t; t.arm(); auto in=t.next(curve); in.wheels_zero=false;
    CHECK(t.cycle(in).zero()); t.ended(Reason::sensor); }
  { Trial t; t.arm(); auto in=t.next(curve); in.ticks[0]=3;
    CHECK(t.cycle(in).zero()); t.ended(Reason::sensor); }
  { Trial t; t.zeros(5);
    for(int i=0;i<3;++i) { auto in=t.next(); in.command.reset(); CHECK(t.cycle(in).zero()); }
    CHECK(t.cycle(t.permit()).zero()); t.ended(Reason::timeout); }
}

template<typename Mutation>
void reject(Reason reason, Mutation mutate) {
  Trial t;
  t.begin();
  auto in=t.next(curve);
  mutate(in, t.now);
  CHECK(t.cycle(in).zero());
  t.ended(reason);
}

void faults() {
  reject(Reason::identity, [](Input &i,Time){ ++i.sender; });
  reject(Reason::identity, [](Input &i,Time){ ++i.goal; });
  reject(Reason::identity, [](Input &i,Time){ i.active=false; });
  reject(Reason::identity, [](Input &i,Time){ i.publishers=2; });
  reject(Reason::identity, [](Input &i,Time){ i.publishers=0; });
  reject(Reason::identity, [](Input &i,Time){ ++i.sensor_source; });
  reject(Reason::identity, [](Input &i,Time){ i.unique_sensors=false; });
  reject(Reason::approval, [](Input &i,Time t){ i.manual=Approval{7,t.mono-ms}; });
  reject(Reason::ack, [](Input &i,Time){ --i.ack; });
  reject(Reason::ack, [](Input &i,Time){ --i.ack_at; });
  reject(Reason::watchdog, [](Input &i,Time){ i.watchdog_ok=false; });
  reject(Reason::watchdog, [](Input &,Time &t){ t.wall+=50*ms; t.mono+=50*ms; });
  reject(Reason::clock, [](Input &,Time &t){ t.wall-=50*ms; });
  reject(Reason::clock, [](Input &,Time &t){ t.mono-=51*ms; });
  reject(Reason::clock, [](Input &,Time &t){ t.wall+=31*ms; });
  reject(Reason::sensor, [](Input &i,Time){ i.scan->clear=false; });
  reject(Reason::sensor, [](Input &i,Time){ i.scan->stamp-=50*ms; });
  reject(Reason::sensor, [](Input &i,Time){ i.imu_ok=false; });
  reject(Reason::sensor, [](Input &i,Time){ i.odom_ok=false; });
  reject(Reason::sensor, [](Input &i,Time){ i.board_ok=false; });
  reject(Reason::sensor, [](Input &i,Time){ i.interlocks_ok=false; });
  reject(Reason::sensor, [](Input &i,Time){ i.x=NAN; });
  reject(Reason::sensor, [](Input &i,Time){ --i.imu_stamp; });
  reject(Reason::sensor, [](Input &i,Time){ i.read_at-=50*ms; });
  reject(Reason::sensor, [](Input &i,Time){ i.wheel_stamp-=50*ms;
      i.imu_stamp=i.odom_stamp=i.wheel_stamp; });
  reject(Reason::distance, [](Input &i,Time){ i.x=.121; });
  reject(Reason::command, [](Input &i,Time){ ++i.command->stamp; });
  reject(Reason::command, [](Input &i,Time){ i.command->stamp-=50*ms; });
  reject(Reason::command, [](Input &i,Time){ i.command->stamp-=51*ms; });
  reject(Reason::command, [](Input &i,Time){ i.command->velocity.linear=.03001; });
  reject(Reason::command, [](Input &i,Time){ i.command->velocity.angular=-.10001; });
  reject(Reason::command, [](Input &i,Time){ i.command->velocity.linear=-.001; });
  reject(Reason::command, [](Input &i,Time){ i.command->velocity.angular=INFINITY; });
  reject(Reason::command, [](Input &i,Time){ i.command->velocity.linear=NAN; });
  reject(Reason::stop, [](Input &i,Time){ i.command->velocity={}; });
}

void deadlines() {
  { Trial t; t.begin();
    for(int i=1;i<=4;++i) {
      auto in=t.next(); in.command.reset();
      CHECK(t.cycle(in).zero() == (i==4));
    }
    t.ended(Reason::timeout); }
  { Trial t; t.begin();
    for(int i=1;i<=10;++i) {
      auto in=t.next(curve);
      if(i<10) in.scan.reset();  // new scan exactly at expiry is too late
      CHECK(t.cycle(in).zero() == (i==10));
    }
    t.ended(Reason::sensor); }
  { Trial t; t.begin();
    for(int i=1;i<=5;++i) {
      auto in=t.next(curve);
      if(i==3) in.command->stamp-=100*ms;
      else if(i<5) in.command.reset();
      CHECK(t.cycle(in).zero() == (i==5));
    }
    t.ended(Reason::timeout); }
  { Trial t; t.arm();
    int n=0;
    for(;n<200;++n) {
      auto in=t.next({.005,.06*std::sin(n*.10)});
      if(t.cycle(in).zero()) break;
    }
    CHECK(n>=150 && n<160);
    t.ended(Reason::timeout); }
  { Trial t; t.arm();
    int n=0;
    for(;n<100;++n) {
      auto in=t.next({.03,.07*std::cos(n*.2)});
      in.x=in.y=0; // a frozen reported distance cannot defeat the command integral
      if(t.cycle(in).zero()) break;
    }
    CHECK(n>70 && n*.05*.03<=distance_limit);
    t.ended(Reason::distance); }
  { Trial t; t.begin();
    for(int i=0;i<15 && t.session.state()==State::driving;++i) {
      auto in=t.next(curve);
      in.x=(i%2)*.01; // short excursions still consume the measured path budget
      t.cycle(in);
    }
    t.ended(Reason::distance); }
}

// Check an actual elapsed command lease on the PTY as well as the exact
// boundaries above. Only the synthetic sensors keep ticking after the cut.
void elapsed_silence() {
  using namespace std::chrono;
  Trial t;
  auto poll = [&] {
    std::this_thread::sleep_for(milliseconds(20));
    t.now.mono = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
    t.now.wall = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
  };
  for(int i=0; i<5; ++i) { poll(); t.zeros(1); }
  poll(); CHECK(t.cycle(t.permit()).zero());
  poll(); t.zeros(1);
  poll();
  const int64_t sent = t.now.mono;
  CHECK(!t.cycle(t.next(curve)).zero());
  int64_t elapsed = 0;
  while (t.session.state()==State::driving) {
    poll();
    auto in=t.next();
    in.command.reset();
    elapsed=t.now.mono-sent;
    const auto got=t.cycle(in);
    CHECK(got.zero()==(t.session.state()==State::ended));
    CHECK(elapsed < 300*ms);
  }
  CHECK(elapsed>=199*ms);
  t.ended(Reason::timeout);
  std::cout << "PTY silence, first zero after " << elapsed/1e6 << " ms at watchdog poll.\n";
}

void curves() {
  Trial t;
  t.arm();
  for(int n=0;n<64;++n) {
    Velocity wanted{.020+.005*std::cos(.21*n), .090*std::sin(.17*n)};
    auto in=t.next(wanted);
    if(n%4) in.scan.reset();
    const auto got=t.cycle(in);
    CHECK(got.linear==wanted.linear && got.angular==wanted.angular);
  }
  CHECK(std::hypot(t.x,t.y)>.05);
  CHECK(t.cycle(t.next()).zero());
  t.ended(Reason::stop);
}
}  // namespace

int main() {
  approvals();
  faults();
  deadlines();
  curves();
  elapsed_silence();
  std::cout << "PTY only: 64 changing curve samples over 3.2 synthetic seconds. "
               "Approval, identity, stop, fault and budget checks passed.\n";
}
