"""Isolated bus model. Every simulated instruction refreshes both timers."""
import subprocess
from pathlib import Path

import pytest


@pytest.fixture(scope='module')
def stop_model(tmp_path_factory):
    folder = tmp_path_factory.mktemp('bus_stop')
    source = folder / 'model.cpp'
    source.write_text(r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <type_traits>
struct ParamForSyncReadInst_t {
  uint16_t addr,length;
  uint8_t id_count;
  struct {uint8_t id;} xel[2];
};
struct RecvInfoFromStatusInst_t {
  uint8_t id_count;
  struct {uint8_t id,error; uint16_t length; uint8_t data[32];} xel[2];
};
#include "bus_stop.hpp"
#include "fault_bus.hpp"
using namespace bus_stop;
static_assert(!std::is_copy_constructible<Stop>::value,"do not duplicate a live transaction");

// A dropped zero can leave the last nonzero goal latched. Even queries
// refresh the timer. Timeout here is a simulation, not evidence of braking.
struct Motor {
  int goal=5;
  uint32_t last=0;
  void tick(uint32_t t) { if(t-last>=100) goal=0; }
  void packet(uint32_t t,bool zero=false) {tick(t); last=t; if(zero) goal=0;}
};
struct Port {
  bool open=true, stuck=false;
  bool getOpenState() const {return open;}
  void setOpenState(bool state) {assert(!state); if (!stuck) open=state;}
};
struct Bus {
  Port *p;
  Port *getPort() {return p;}
};

int main(int argc,char **argv) {
  assert(argc==2);
  auto is=[&](const char *s){return std::strcmp(argv[1],s)==0;};
  Stop s;
  uint32_t t=is("wrap") ? UINT32_MAX-2 : 50;
  assert(!s.latched() && s.next(t)==Action::none);
  // Previous diagnostic snapshot must be invalidated on stop, before any I/O.
  wheel_watchdog::invalidate();
  wheel_watchdog::Report old;
  old.generation=wheel_watchdog::detail::generation();
  old.result=wheel_watchdog::Result::matched; old.boot_id=3;
  old.started_ms=t; old.finished_ms=t; old.ticks=5;
  assert(old.fresh(t,3));
  if (is("missing_port") || is("stuck_port") || is("changed_port") || is("reopen")) {
    Port first,second;
    Bus bus{is("missing_port") ? nullptr : &first};
    first.stuck=is("stuck_port");
    fault_bus::Silence gate;
    assert(gate.trip(bus)==(is("changed_port") || is("reopen")));
    assert(gate.latched() && !old.fresh(t,3));
    if (is("changed_port") || is("missing_port")) bus.p=&second;
    if (is("reopen")) first.open=true;
    first.stuck=false;
    assert(!gate.trip(bus) && !bus.p->open && gate.latched());
    assert(!gate.trip(bus));  // keep initial failure, including a transient reopen
    return 0;
  }
  s.trip(t);
  assert(!old.fresh(t,3) && s.latched() && s.cut_required());
  if (is("dropped_zero")) {
    Motor left,right;
    assert(s.next(t)==Action::zero_pair);
    left.packet(t,true);
    right.packet(t,false);  // write did not take effect on the right
    s.sent(t,true);
    assert(s.next(t+1)==Action::read_pair);
    left.packet(t+1);
    right.packet(t+1);
    s.observe(t+2,{1,true,t+1,left.goal,0},{2,true,t+1,right.goal,1});
    assert(s.result()==Result::right_unconfirmed && s.cut_required());
    for (uint32_t i=3;i<=101;++i) {
      assert(s.next(t+i)==Action::none);
      right.tick(t+i);
      assert(right.goal==(i<101 ? 5 : 0));
    }
    // Timer expiry simulated on the motor does not prove a stop to the board.
    assert(s.result()==Result::right_unconfirmed && s.cut_required());
    return 0;
  }
  if (is("unexpected")) {
    s.sent(t,true);
    assert(!s.zero_sent() && s.result()==Result::unexpected);
  } else if (is("late_start")) {
    assert(s.next(t+20)==Action::none && s.result()==Result::timeout);
  } else {
    assert(s.next(t)==Action::zero_pair);
    s.trip(t);
    assert(s.next(t)==Action::none && !s.zero_sent());
    if (is("send_timeout")) {
      s.sent(t+20,true);
      assert(!s.zero_sent() && s.result()==Result::timeout);
    } else if (is("send_failed")) {
      s.sent(t+1,false);
      assert(!s.zero_sent() && s.result()==Result::send_failed);
    } else {
      s.sent(t+1,true);
      assert(s.zero_sent() && s.next(t+1)==Action::none);
      if (is("rollback")) {
        assert(s.next(t)==Action::none && s.result()==Result::timeout);
      } else if (is("repeat")) {
        s.trip(t+19);
        assert(s.next(t+20)==Action::none && s.result()==Result::timeout);
      } else if (is("early_reply")) {
        s.observe(t+1,{1,true,t+1,0,0},{2,true,t+1,0,0});
        assert(s.result()==Result::unexpected);
      } else {
        assert(s.next(t+2)==Action::read_pair && s.next(t+2)==Action::none);
        Reading l{1,true,t+2,0,0},r{2,true,t+2,0,0};
        if (is("no_bus") || is("left_drop")) l=Reading{};
        if (is("no_bus") || is("right_drop")) r=Reading{};
        if (is("invalid_pair")) l.valid=r.valid=false;
        if (is("left_goal")) l.goal=-1;
        if (is("right_motion")) r.velocity=1;
        if (is("both")) {l.goal=1; r.velocity=-1;}
        if (is("duplicate")) r.id=1;
        if (is("old")) l.started_ms=t+1;
        if (is("future")) r.started_ms=t+4;
        if (is("no_reply")) assert(s.next(t+20)==Action::none);
        s.observe(t+(is("late_reply") ? 20 : is("boundary") ? 19 : 3),l,r);
        if (is("no_reply") || is("late_reply")) assert(s.result()==Result::timeout);
        else if (is("no_bus")) assert(s.result()==Result::no_bus);
        else if (is("both") || is("invalid_pair")) assert(s.result()==Result::both_unconfirmed);
        else if (is("left_drop") || is("left_goal") || is("old"))
          assert(s.result()==Result::left_unconfirmed && s.right()==Wheel::zero);
        else if (is("right_drop") || is("right_motion") || is("duplicate") || is("future"))
          assert(s.result()==Result::right_unconfirmed && s.left()==Wheel::zero);
        else {
          assert(s.result()==Result::zero_observed && s.left()==Wheel::zero &&
                 s.right()==Wheel::zero);
          if (is("stray") || is("second_reply") || is("second_sent")) {
            if (is("second_reply")) s.observe(t+4,l,r);
            else if (is("second_sent")) s.sent(t+4,true);
            else s.stray_packet();
            assert(s.result()==Result::unexpected && s.left()!=Wheel::zero);
          }
        }
        if (is("left_goal")) assert(s.left()==Wheel::residual_goal);
        if (is("right_motion")) assert(s.right()==Wheel::moving);
      }
    }
  }
  // Even repeated host reconnects and poll cycles must not restart the bus.
  Motor busy,quiet;
  for (uint32_t elapsed=20;elapsed<=500;elapsed+=20) {
    busy.packet(elapsed);
    s.trip(t+elapsed);
    if (s.next(t+elapsed)!=Action::none) quiet.packet(elapsed);
    quiet.tick(elapsed);
    assert(s.latched() && s.cut_required());
  }
  assert(busy.goal==5 && quiet.goal==0);
}
""")
    binary = folder / 'model'
    subprocess.run(['g++', '-std=c++11', '-pedantic', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all',
                    '-I', str(Path(__file__).parent), str(source), '-o', binary], check=True)
    return binary


@pytest.mark.parametrize('case', [
    'ok', 'wrap', 'unexpected', 'late_start', 'send_timeout', 'send_failed', 'rollback',
    'repeat', 'early_reply', 'no_bus', 'left_drop', 'right_drop', 'left_goal', 'right_motion',
    'both', 'duplicate', 'old', 'future', 'no_reply', 'late_reply', 'stray',
    'dropped_zero', 'invalid_pair', 'boundary', 'second_reply', 'second_sent',
    'missing_port', 'stuck_port', 'changed_port', 'reopen',
])
def test_stop(stop_model, case):
    subprocess.run([stop_model, case], check=True, cwd=stop_model.parent, timeout=2)
