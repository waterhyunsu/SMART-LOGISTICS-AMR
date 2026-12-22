// Standalone C++17 regression tests. No ROS, serial port or motor interface.
#include "feedback_guard.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace moveit_guard;

struct Trial {
  Watchdog w;
  Time now{1000000000, 1000000000000};
  void advance(int ms) {now.mono += ms * 1000000LL; now.wall += ms * 1000000LL;}
  void send(double v, int lag=0, double turn=0, int source=1) {
    w.receive(now, now.wall-lag*1000000LL, std::to_string(source), v, turn);
  }
  bool stopped() {
    auto c=w.output(now);
    return !c.linear && !c.angular;
  }
  void prepare() {
    for(int i=0;i<4;++i) {advance(40); send(0);}
    assert(w.approve(now,now.mono));
    advance(40); send(0);
    assert(stopped());
  }
  void drive() {prepare(); advance(40); send(.02); assert(w.output(now).linear==2);}
};
int main() {
  // Same strict thresholds as the original gate, including a rejected board wrap.
  assert(!classify_feedback(0, 0, 0, 200000000).reason);
  constexpr int64_t start = 1000000000;
  assert(!classify_feedback(100, 279, start, start+179999999).reason);
  const auto timing = [](uint32_t tick, int64_t elapsed) {
    return classify_feedback(100, tick, start, start+elapsed);
  };
  const auto duplicate = timing(100, 106000000);
  assert(duplicate.reason == std::string("board_duplicate"));
  assert(duplicate.board_delta_ms == 0 && duplicate.host_delta_ns == 106000000);
  const auto backward = timing(99, 50000000);
  assert(backward.reason == std::string("board_backward") && backward.board_delta_ms == -1);
  const auto wrap = classify_feedback(UINT32_MAX, 0, start, start+1);
  assert(wrap.reason == std::string("board_backward") && wrap.board_delta_ms == -4294967295LL);
  assert(timing(280, 179999999).reason == std::string("board_gap"));
  assert(timing(279, 180000000).reason == std::string("host_gap"));
  assert(timing(280, 180000000).reason == std::string("board_and_host_gap"));
  // Advancing board time alone cannot prove a new host observation.
  const auto host_duplicate = timing(150, 0);
  assert(host_duplicate.reason && host_duplicate.reason == std::string("host_duplicate"));
  assert(host_duplicate.host_delta_ns == 0);
  const auto host_backward = timing(150, -1);
  assert(host_backward.reason && host_backward.reason == std::string("host_backward"));
  assert(host_backward.host_delta_ns == -1);
  assert(!timing(150, 1).reason);

  // Approval must be fresh relative to the fourth post-ACK stationary read.
  StopEvidence stop;
  stop.zero_ack(1);
  for (int i=2; i<=5; ++i) stop.wheels(i, i, true, {});
  assert(stop.ready(5));
  stop.motion();
  for (int i=6; i<=10; ++i) stop.wheels(i, i, true, {});
  assert(!stop.ready(10));
  stop.zero_ack(12);
  stop.wheels(11, 13, true, {});  // Captured before zero, processed afterwards.
  for (int i=14; i<=16; ++i) {stop.zero_ack(i); stop.wheels(i, i, true, {});}
  assert(!stop.ready(16));
  stop.wheels(17, 18, true, {});
  assert(!stop.ready(17) && stop.ready(18));
  stop.wheels(19, 20, false, {});
  assert(!stop.ready(21));
  for (int i=22; i<=40; ++i) {
    stop.wheels(i, i, true, {i, 0});
    assert(!stop.ready(i));
  }
  stop.wheels(41, 41, true, {INT32_MIN, INT32_MAX});
  for (int i=42; i<=45; ++i) stop.wheels(i, i, true, {INT32_MAX, INT32_MIN});
  assert(stop.ready(45));
  assert(!stop.wheels(46, 46, true, {INT32_MIN, INT32_MAX}));
  assert(!stop.ready(46));

  Time first{1000000000, 2000000000};
  const Telemetry::Sources sources{"imu", "joints", "corrector", "driver"};
  Telemetry sensors(first.mono);
  assert(!sensors.ready(first, first.mono));
  assert(sensors.graph(first, sources));
  assert(!sensors.ready(first, first.mono));
  sensors.produced(first.wall);
  assert(sensors.receive(first, Telemetry::odom, first.wall, "driver"));
  assert(!sensors.ready(first, first.mono));
  assert(sensors.receive(first, Telemetry::corrected, first.wall, "corrector"));
  assert(sensors.ready(first, first.mono));
  assert(!sensors.ready(first, first.mono - 1));
  assert(!sensors.receive(first, Telemetry::corrected, first.wall, "corrector"));
  assert(!sensors.graph(first, {"imu", "joints", "switched", "driver"}));
  assert(!sensors.graph(first, {"imu", "joints", "corrector", ""}));
  Time next{first.mono + 150000000, first.wall + 150000000};
  assert(!sensors.receive(next, Telemetry::odom, next.wall, "driver")); // Not a board stamp.
  sensors.produced(next.wall);
  assert(!sensors.receive(next, Telemetry::odom, next.wall, "replacement"));
  assert(sensors.receive(next, Telemetry::corrected, next.wall, "corrector"));
  assert(sensors.graph(next, sources));
  Time late{first.mono + 250000000, first.wall + 250000000};
  assert(sensors.expired(late));  // New IMU alone cannot renew /odom.
  assert(!sensors.receive(late, Telemetry::odom, next.wall, "driver"));
  assert(Telemetry(first.mono).expired({first.mono+5000000000, first.wall+5000000000}));
  {Trial t; assert(!t.w.approve(t.now,t.now.mono)); t.send(.02); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(199); assert(!t.stopped()); t.advance(1); assert(t.stopped());
   t.advance(1); t.send(.02); assert(t.stopped()); t.drive();}
  {Trial t; t.drive(); t.advance(201); t.send(.02); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(100); t.send(.02,80); t.advance(120); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(0); t.advance(10); t.send(.02); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.02,40); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.02,-1); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.02,0,0,2); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.02,0,.05); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.02,0,NAN); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.031); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(INFINITY); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(-.02); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.send(.001); assert(t.stopped());}
  {Trial t; t.drive(); t.now.wall-=1000000000; assert(t.stopped());}
  {Trial t; t.drive(); t.now.mono-=1000; assert(t.stopped());}
  {Trial t; t.drive(); t.w.fault(); assert(t.stopped());
   for(int n=0;n<5;++n){t.advance(40);t.send(0);} assert(!t.w.approve(t.now,t.now.mono));}
  {Trial t; t.drive(); for(int n=0;n<21;++n){t.advance(50);t.send(.02);} assert(t.stopped());}
  {Trial t; t.prepare(); t.advance(30); t.send(0,0,-.08); assert(t.w.output(t.now).angular==-8);}
  {Trial t; t.prepare(); t.advance(30); t.send(0,0,.101); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(40); t.w.reject(); t.send(.02); assert(t.stopped());}
  {Trial t; t.drive(); t.advance(160); t.send(.02,150); assert(t.stopped());}
  {Trial t; t.prepare(); t.advance(30); t.send(.02,0,0,2); assert(t.stopped());}
  {Trial t; for(int i=0;i<4;++i){t.advance(40); t.send(0);}assert(t.w.approve(t.now,t.now.mono));
   t.advance(20); t.send(.02);assert(t.stopped());}
  {Trial t; t.prepare();
   for (int n=0;n<20;++n) {t.advance(50); t.send(0);}
   t.advance(10); t.send(.02); assert(t.stopped());}
  {Trial t; for(int i=0;i<4;++i){t.advance(40);t.send(0);}
   assert(!t.w.approve(t.now,t.now.mono-50000000));}
  {Trial t; t.drive(); assert(t.w.moving()); t.advance(41); t.send(0,0,.08);
   assert(t.stopped()); assert(!t.w.moving());}
  std::cout << "Command, post-stop and telemetry watchdog checks passed\n";
}
