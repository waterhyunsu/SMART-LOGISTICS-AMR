"""Native fake reads only. There is no DYNAMIXEL transport or write interface."""
import subprocess
from pathlib import Path

import pytest


@pytest.fixture(scope='module')
def probe(tmp_path_factory):
    folder = tmp_path_factory.mktemp('wheel_watchdog')
    source = folder / 'mock.cpp'
    source.write_text(r"""
#include <cassert>
#include <cstdint>
#include <cstring>
struct ParamForSyncReadInst_t {
  uint16_t addr, length;
  uint8_t id_count;
  struct {uint8_t id;} xel[2];
};
struct RecvInfoFromStatusInst_t {
  uint8_t id_count;
  struct {uint8_t id, error; uint16_t length; uint8_t data[32];} xel[2];
};
#include "wheel_watchdog.hpp"

static uint32_t now;
static uint32_t clock_ms() {return now;}
struct Reader {
  int reads = 0;
  uint32_t delay = 1;
  const char *scenario;
  bool off = false;
  bool v45 = false;
  bool is(const char *s) {return std::strcmp(scenario,s)==0;}
  bool syncRead(const ParamForSyncReadInst_t &q, RecvInfoFromStatusInst_t &r, uint32_t timeout) {
    assert(timeout && timeout <= 10 && q.id_count==2 && q.xel[0].id==1 && q.xel[1].id==2);
    const uint16_t address[]={0,60,64,98}, size[]={12,1,7,1};
    const int slot=reads+(!v45 && reads>0);
    assert(slot<4 && q.addr==address[slot] && q.length==size[slot]);
    ++reads;
    now+=delay;
    if (is("rollback") && reads==2) now-=3;
    if (is("late") && reads==2) now+=100;
    if (is("limit") && q.addr==98) now+=100-reads;
    if (is("fail") && reads==1) return false;
    if (is("stale") && q.addr==98) return true;  // scratch still contains previous values
    r.id_count = is("partial") ? 1 : 2;
    for (int i=0; i<2; ++i) {
      auto &p = r.xel[i];
      p.id = i+1;
      p.length = q.length;
      p.error = 0;
      std::memset(p.data,0,sizeof(p.data));
      if (q.addr==0) {
        p.data[0]=6; p.data[1]=4; p.data[6]=v45 ? 45 : 38; p.data[7]=p.id; p.data[11]=1;
        if (is("different_model") && i) p.data[0]=7;
        if (is("wrong_id") && i) p.data[7]=1;
        if (is("unsupported")) p.data[6]=37;
        if (is("invalid_version")) p.data[6]=255;
        if (is("version_split") && i) p.data[6]=39;
        if (is("mode") && !i) p.data[11]=3;
        if (is("torque_by_goal")) p.data[10]=8;
        if (is("short_id")) --p.length;
      } else if (q.addr==60) {
        if (is("auto_torque") && i) p.data[0]=1;
        if (is("restore") && !i) p.data[0]=2;
        if (is("reserved")) p.data[0]=4;
        if (is("short_startup")) p.length=0;
        if (is("bad_startup")) p.error=1;
      } else if (q.addr==64) {
        p.data[0]=off ? 0 : 1;
        if (is("mixed_torque") && i) p.data[0]^=1;
        if (is("wrong_torque")) p.data[0]^=1;
        if (is("fault") && !i) p.data[6]=4;
        if (is("missing_health")) --p.length;
      } else {
        p.data[0]=is("tiny") ? 1 : 5;
        if (is("unexpected")) p.data[0]=4;
        if (is("too_long")) p.data[0]=6;
        if (is("asymmetry") && i) --p.data[0];
        if (is("disabled")) p.data[0]=0;
        if (is("tripped")) p.data[0]=255;
        if (is("error") && !i) p.error=0x80;
        if (is("wrong_length")) p.length=2;
        if (is("duplicate")) p.id=1;
      }
    }
    return true;
  }
};
int main(int argc,char **argv) {
  assert(argc==3);
  Reader bus;
  bus.scenario=argv[1];
  bus.off=std::strcmp(argv[2],"preflight")==0;
  bus.v45=bus.is("v45") || bus.is("auto_torque") || bus.is("restore") || bus.is("reserved") ||
          bus.is("short_startup") || bus.is("bad_startup") || bus.is("limit");
  RecvInfoFromStatusInst_t scratch{};
  unsigned ticks = bus.is("tiny") ? 1 : bus.is("zero") ? 0 : bus.is("long") ? 6 :
                   bus.is("overflow") ? 261 : 5;
  if (bus.is("wrap")) now=UINT32_MAX-1;
  const uint32_t start=now;
  using namespace wheel_watchdog;
  const auto clock=bus.is("no_clock") ? nullptr : clock_ms;
  const uint32_t boot=bus.is("no_boot") ? 0 : 42;
  const auto report=bus.off ? inspect(bus,scratch,clock,boot,ticks,Check::torque_off) :
                              inspect(bus,scratch,clock,boot,ticks);
  if (bus.is("ok") || bus.is("wrap") || bus.is("tiny") || bus.is("v45")) {
    assert(bus.reads==(bus.v45 ? 4 : 3));
    assert(report.firmware==(bus.v45 ? 45 : 38) && report.ticks==ticks);
    if (bus.off) {
      assert(report.result==Result::preflight);
      assert(!report.fresh(now,42) && !report.fresh(start+ticks*20-1,42));
      return 0;
    }
    assert(report.result==Result::matched && report.fresh(now,42));
    assert(!report.fresh(now,43) && !report.fresh(now,0));
    assert(!report.fresh(start,42));
    assert(report.fresh(start+ticks*20-1,42));
    assert(!report.fresh(start+ticks*20,42));
    // Do not reuse an old report or allow partial replies to inherit previous bytes.
    bus.reads=0;
    bus.scenario="stale";
    const auto bad=inspect(bus,scratch,clock_ms,42,ticks);
    assert(!bad.fresh(now,42) && !report.fresh(now,42));
    bus.reads=0;
    bus.scenario=argv[1];
    const auto previous=inspect(bus,scratch,clock_ms,42,ticks);
    assert(previous.fresh(now,42));
    bus.reads=0;
    const auto current=inspect(bus,scratch,clock_ms,43,ticks);
    assert(!previous.fresh(now,42) && current.fresh(now,43));
    invalidate();
    assert(!current.fresh(now,43));
    bus.reads=0;
    const auto active=inspect(bus,scratch,clock_ms,43,ticks);
    assert(active.fresh(now,43));
    bus.reads=0;
    bus.off=true;
    const auto off=inspect(bus,scratch,clock_ms,43,ticks,Check::torque_off);
    assert(!active.fresh(now,43) && !off.fresh(now,43) && off.result==Result::preflight);
  } else {
    assert(!report.fresh(now,42) && report.result!=Result::preflight);
    if (bus.is("auto_torque") || bus.is("restore") || bus.is("reserved"))
      assert(report.result==Result::startup);
    if (bus.is("bad_startup") || bus.is("short_startup") || bus.is("error"))
      assert(report.result==Result::response);
    if (bus.is("unsupported")) assert(report.result==Result::firmware);
    if (bus.is("mode") || bus.is("torque_by_goal")) assert(report.result==Result::mode);
    if (bus.is("wrong_torque") || bus.is("mixed_torque")) assert(report.result==Result::torque);
    if (bus.is("disabled")) assert(report.result==Result::disabled);
    if (bus.is("tripped")) assert(report.result==Result::tripped);
    if (bus.is("late") || bus.is("rollback")) assert(bus.reads==2);
    if (bus.is("limit")) assert(report.result==wheel_watchdog::Result::late);
    if (bus.is("unexpected") || bus.is("too_long"))
      assert(report.result==wheel_watchdog::Result::unexpected_timeout);
    if (bus.is("no_clock") || bus.is("no_boot") || bus.is("zero") || bus.is("overflow") ||
        bus.is("long")) assert(!bus.reads);
  }
}
""")
    binary = folder / 'probe'
    subprocess.run(['g++', '-std=c++11', '-pedantic', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all',
                    '-I', str(Path(__file__).parent), str(source), '-o', binary], check=True)
    return binary


@pytest.mark.parametrize('case', [
    'ok', 'wrap', 'tiny', 'rollback', 'late', 'fail', 'partial', 'stale', 'error',
    'different_model', 'wrong_id', 'unsupported', 'invalid_version', 'version_split', 'mode',
    'torque_by_goal', 'short_id', 'mixed_torque', 'wrong_torque', 'fault', 'missing_health',
    'v45', 'auto_torque', 'restore', 'reserved', 'short_startup', 'bad_startup', 'asymmetry',
    'disabled', 'tripped', 'wrong_length', 'duplicate', 'no_boot', 'no_clock',
    'zero', 'long', 'overflow', 'unexpected', 'too_long', 'limit',
])
@pytest.mark.parametrize('mode', ['active', 'preflight'])
def test_watchdog(probe, case, mode):
    subprocess.run([probe, case, mode], check=True, cwd=probe.parent, timeout=2)
