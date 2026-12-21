// Standalone C++17 regression tests. No ROS, serial port or motor interface.
#include "watchdog.hpp"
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
  std::cout << "27 watchdog cases passed\n";
}
