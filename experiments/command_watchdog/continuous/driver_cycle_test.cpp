// Exercise the same synchronous selection boundary without opening any device.
#include "driver_cycle.hpp"
#include <iostream>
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
  int64_t wait = 0, send_time = ms;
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
    sent.push_back(c);
    advance(send_time);
    return !lost;
  }
};
struct Trial {
  TestPort port;
  DriverCycle driver{binding};
  Input input(double v = 0) {
    Input in;
    in.sources = binding;
    in.publishers = 1;
    in.active = in.unique_sensors = in.watchdog_ok = true;
    in.interlocks_ok = in.clearance_ok = in.localized = true;
    in.telemetry_ok = in.torque_on = in.buttons_clear = in.board_ok = true;
    in.voltage_cv = 1200;
    auto now = port.now;
    const auto stamp = now.wall-ms;
    const bool stopped = driver.state()!=State::driving;
    const int tick = stopped ? 0 : static_cast<int>(port.sent.size());
    in.sample = Sample{now.mono-ms, static_cast<uint32_t>(now.mono/ms),
                       stamp,stamp,stamp,{tick,tick},{!stopped,!stopped},0.,0.,0.};
    in.scan = Scan{stamp,true,0};
    in.command = Twist{binding.goal,binding.sender,binding.navigator,stamp,v};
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
    in.manual = Approval{binding.goal,port.now.mono-ms};
    CHECK(step(in));
    CHECK(step(input()));
    CHECK(step(input(.02)));
    CHECK(port.sent.back().linear == 2);
  }
  void locked() {
    CHECK(driver.state()==State::ended);
    CHECK(!port.sent.back().linear && !port.sent.back().angular);
    CHECK(!step(input(.02)));
    CHECK(!port.sent.back().linear);
  }
};
}

int main() {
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
