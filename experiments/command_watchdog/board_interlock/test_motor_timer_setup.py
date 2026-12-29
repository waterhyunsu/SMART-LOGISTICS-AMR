"""Torque-off setup on a synthetic pair. No device, serial port or ROS graph."""
import os
import subprocess
from pathlib import Path

import pytest


HERE = Path(__file__).resolve().parent
PROBE = r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdlib>
struct ParamForSyncReadInst_t {
  uint16_t addr, length;
  uint8_t id_count;
  struct {uint8_t id;} xel[2];
};
struct RecvInfoFromStatusInst_t {
  uint8_t id_count;
  struct {uint8_t id; uint16_t length; uint8_t error, data[32];} xel[2];
};
namespace DYNAMIXEL {
struct XELInfoSyncWrite_t {uint8_t *p_data; uint8_t id;};
struct InfoSyncWriteInst_t {
  uint16_t addr, addr_length;
  XELInfoSyncWrite_t *p_xels;
  uint8_t xel_count;
  bool is_info_changed;
};
}
#include "motor_timer_setup.hpp"

static uint32_t now;
static uint32_t clock_ms() { return now; }
static bool ready = true;
static bool eligible() { return ready; }
static const char *scenario;
static bool is(const char *s) { return std::strcmp(scenario,s)==0; }

struct Bus {
  unsigned writes=0, reads=0, drop_at=0;
  uint8_t ticks[2]{};
  void step() {
    assert(ready);
    now+=is("deadline") ? 11 : 1;
    if (reads+writes==drop_at) ready=false;
  }
  bool syncRead(const ParamForSyncReadInst_t &q, RecvInfoFromStatusInst_t &r, uint32_t timeout) {
    assert(q.id_count==2 && q.xel[0].id==1 && q.xel[1].id==2 && timeout==10);
    assert(r.id_count==0 && r.xel[0].length==0 && r.xel[1].length==0);
    const unsigned slot=reads%(is("v38") ? 3 : 4);
    const unsigned addr[]={0,60,64,98}, len[]={12,1,7,1};
    const unsigned index=slot+(is("v38") && slot);
    assert(q.addr==addr[index] && q.length==len[index]);
    ++reads;
    step();
    if (writes && is("missing")) return true;  // previous scratch must not count
    r.id_count=is("partial") ? 1 : 2;
    for (unsigned i=0; i<2; ++i) {
      auto &x=r.xel[i];
      x.id=i+1;
      x.length=q.length;
      x.error=0;
      std::memset(x.data,0,sizeof(x.data));
      if (!q.addr) {
        x.data[0]=6; x.data[1]=4;
        x.data[6]=is("v38") ? 38 : 45;
        x.data[7]=i+1; x.data[11]=1;
        if (writes && is("changed_firmware")) x.data[6]=46;
        if (is("model") && i) x.data[0]=7;
        if (is("identity") && !i) x.data[7]=2;
        if (is("old")) x.data[6]=37;
        if (is("asymmetric") && i) ++x.data[6];
        if (is("mode")) x.data[11]=3;
        if (is("auto")) x.data[10]=8;
      } else if (q.addr==60) {
        if (is("startup") || (writes && is("restore"))) x.data[0]=2;
      } else if (q.addr==64) {
        x.data[4]=2;
        if (i && (is("on") || (writes && is("enabled")))) x.data[0]=1;
        if (i && is("weak_reply")) x.data[4]=1;
        if (is("pending") || (writes && is("new_pending"))) x.data[5]=1;
        if (is("fault") || (writes && is("new_fault"))) x.data[6]=4;
      } else {
        x.data[0]=ticks[i];
        if (is("short") || (writes && is("post_short"))) x.length=0;
        if (is("error") || (writes && is("post_alert"))) x.error=128;
        if (is("duplicate")) x.id=1;
      }
    }
    if (writes && is("deadline") && q.addr==98) ++now;
    return !is("read_failed");
  }
  bool syncWrite(DYNAMIXEL::InfoSyncWriteInst_t *p) {
    assert(!writes && reads==(is("v38") ? 3U : 4U));
    assert(!ticks[0] && !ticks[1] && p->addr==98 && p->addr_length==1);
    assert(p->xel_count==2 && p->is_info_changed);
    ++writes;
    step();
    if (is("rollback")) now-=2;
    if (is("late_write")) now+=100;
    for (unsigned i=0; i<2; ++i) {
      const auto &wheel=p->p_xels[i];
      assert(wheel.id==i+1 && *wheel.p_data==5);
      if (!is("ignored") && !(is("one_sided") && i)) ticks[i]=*wheel.p_data;
    }
    return !is("write_failed");
  }
};

int main(int argc, char **argv) {
  assert(argc==3);
  scenario=argv[1];
  Bus bus;
  if (is("configured")) bus.ticks[0]=bus.ticks[1]=5;
  if (is("different")) bus.ticks[0]=bus.ticks[1]=6;
  if (is("split")) bus.ticks[1]=5;
  if (is("trip")) bus.ticks[0]=bus.ticks[1]=255;
  if (is("one_trip")) bus.ticks[1]=255;
  if (is("wrap")) now=UINT32_MAX-4;
  if (is("drop")) {
    bus.drop_at=std::atoi(argv[2]);
    ready=bus.drop_at!=0;
  }
  RecvInfoFromStatusInst_t scratch{};
  const bool ok=motor_timer::prepare(bus,scratch,is("no_clock") ? nullptr : clock_ms,
                                    is("no_monitor") ? nullptr : eligible);
  if (is("drop")) {
    assert(!ok && bus.reads+bus.writes==bus.drop_at);
    assert(bus.writes==(bus.drop_at>=5));
    return 0;
  }
  assert(ok==(is("ok") || is("configured") || is("wrap") || is("v38")));
  assert(bus.writes==unsigned(std::atoi(argv[2])));
  if (ok) {
    assert(bus.ticks[0]==5 && bus.ticks[1]==5);
    assert(bus.reads==(is("v38") ? 6U : is("configured") ? 4U : 8U));
  }
  if (is("write_failed") || is("late_write") || is("rollback")) assert(bus.reads==4);
  if (is("no_clock") || is("no_monitor")) assert(!bus.reads);
}
"""


@pytest.fixture(scope='module')
def probe(tmp_path_factory):
    folder = tmp_path_factory.mktemp('motor_timer')
    (folder / 'probe.cpp').write_text(PROBE)
    subprocess.run([
        'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
        '-fsanitize=undefined', '-fno-sanitize-recover=all', '-I', HERE,
        'probe.cpp', '-o', 'probe',
    ], cwd=folder, check=True)
    return folder / 'probe'


@pytest.mark.parametrize('case', [
    'configured', 'different', 'split', 'trip', 'one_trip', 'model', 'identity', 'old',
    'asymmetric', 'mode', 'auto', 'startup', 'on', 'fault', 'weak_reply', 'pending',
    'short', 'partial', 'duplicate', 'error', 'read_failed', 'no_clock', 'no_monitor',
])
def test_no_write(probe, case):
    subprocess.run([probe, case, '0'], cwd=probe.parent, check=True, timeout=3)


@pytest.mark.parametrize('case', [
    'ok', 'wrap', 'v38', 'write_failed', 'ignored', 'one_sided', 'post_short', 'missing',
    'post_alert', 'changed_firmware', 'restore', 'enabled', 'new_pending', 'new_fault',
    'deadline', 'late_write', 'rollback',
])
def test_single_write_and_verify(probe, case):
    subprocess.run([probe, case, '1'], cwd=probe.parent, check=True, timeout=3)


@pytest.mark.parametrize('step', range(10))
def test_loss_of_monitor_stops_io(probe, step):
    subprocess.run([probe, 'drop', str(step)], cwd=probe.parent, check=True, timeout=3)


SDK_PROBE = r"""
#include <utility/master.h>
#include "motor_timer_setup.hpp"

struct Pair : DXLPortHandler {
  std::deque<uint8_t> input;
  unsigned requests=0, writes=0;
  uint8_t ticks[2]{};
  bool lose_right=false;
  void begin() override { setOpenState(true); }
  void end() override { assert(false); }
  int available() override { return input.size(); }
  int read() override {
    const auto byte=input.front();
    input.pop_front();
    return byte;
  }
  size_t write(uint8_t) override { assert(false); }
  size_t write(uint8_t *p, size_t length) override {
    assert(input.empty() && p[4]==DXL_BROADCAST_ID);
    if (p[7]==DXL_INST_SYNC_WRITE) {
      const uint8_t body[]={98,0,1,0, 1,5, 2,5};
      assert(requests==4 && !writes && length==18);
      assert(std::memcmp(p+8,body,sizeof(body))==0);
      ++writes;
      ticks[0]=p[13];
      if (!lose_right) ticks[1]=p[15];
      return length;  // broadcast receives no acknowledgement
    }
    assert(p[7]==DXL_INST_SYNC_READ && length==16 && p[12]==1 && p[13]==2);
    const unsigned address[]={0,60,64,98}, count[]={12,1,7,1};
    const unsigned i=requests++%4;
    assert(p[8]==address[i] && !p[9] && p[10]==count[i] && !p[11]);
    for (uint8_t id=1; id<=2; ++id) {
      uint8_t table[99]{}, bytes[32]{};
      table[0]=6; table[1]=4; table[6]=45; table[7]=id; table[11]=1;
      table[68]=2; table[98]=ticks[id-1];
      InfoToMakeDXLPacket_t status{};
      assert(!begin_make_dxl_packet(&status,id,2,DXL_INST_STATUS,0,bytes,sizeof(bytes)));
      assert(!add_param_to_dxl_packet(&status,table+p[8],p[10]));
      assert(!end_make_dxl_packet(&status));
      input.insert(input.end(),bytes,bytes+status.generated_packet_length);
    }
    return length;
  }
};

int main() {
  RecvInfoFromStatusInst_t scratch{};
  for (int i=0; i<3; ++i) {
    Pair pair;
    pair.begin();
    pair.lose_right=i==1;
    if (i==2) pair.ticks[0]=pair.ticks[1]=5;
    DYNAMIXEL::Master bus(pair,2.0f);
    assert(motor_timer::prepare(bus,scratch,millis,[]{return true;})==!pair.lose_right);
    assert(pair.writes==(i==2 ? 0u : 1u) && pair.requests==(i==2 ? 4u : 8u));
    assert(pair.input.empty());
  }
}
"""


def test_pinned_timer_packet(tmp_path):
    if not os.getenv('OPENCR_DXL_SRC'):
        pytest.skip('Set OPENCR_DXL_SRC to the pinned Dynamixel2Arduino checkout')
    from test_wire_packet import ARDUINO, DXL

    root = Path(os.environ['OPENCR_DXL_SRC']).resolve()
    revision = subprocess.check_output(['git', '-C', root, 'rev-parse', 'HEAD'], text=True)
    changes = subprocess.check_output(
        ['git', '-C', root, 'status', '--porcelain', '--ignored', '--', 'src'])
    if revision.strip() != DXL or changes:
        raise ValueError('Expected clean pinned Dynamixel2Arduino source')
    src = root / 'src'
    (tmp_path / 'Arduino.h').write_text(
        ARDUINO + '\ninline uint32_t millis() {static uint32_t n=0; return n++/32;}\n')
    (tmp_path / 'avr').mkdir()
    (tmp_path / 'avr/pgmspace.h').write_text('// Native memory.\n')
    (tmp_path / 'probe.cpp').write_text(SDK_PROBE)
    subprocess.run([
        'g++', '-std=c++11', '-D__OPENCR__', '-Wall', '-Wextra', '-fsanitize=undefined',
        '-fno-sanitize-recover=all', '-I', tmp_path, '-I', HERE, '-I', src, 'probe.cpp',
        src / 'utility/master.cpp', src / 'utility/port_handler.cpp', src / 'dxl_c/protocol.cpp',
        '-o', 'probe',
    ], cwd=tmp_path, check=True)
    subprocess.run([tmp_path / 'probe'], cwd=tmp_path, check=True, timeout=3)
