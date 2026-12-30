"""Offline USB diagnostic for the fixed Waffle image. No physical-stop verdict.

Set MOVEIT_DIAGNOSTIC_SRC to the archived fixed/turtlebot3_ros2 and
OPENCR_DXL_SRC to the pinned Dynamixel2Arduino source. Use temporary copies.
"""
from hashlib import sha256
import os
from pathlib import Path
import subprocess

import pytest

HERE = Path(__file__).resolve().parent
PATCH = HERE / 'stop_observation.patch'
FIXED = '85c2d0c8cade47b2bfd0663363a1a9f0afe9e08f5812e0f23dc000432d4b36a1'


def test_stop_observation(tmp_path):
    if not os.getenv('MOVEIT_DIAGNOSTIC_SRC') or not os.getenv('OPENCR_DXL_SRC'):
        pytest.skip('requires the archived diagnostic source and pinned Dynamixel2Arduino')
    source = Path(os.environ['MOVEIT_DIAGNOSTIC_SRC']).resolve() / 'src/turtlebot3'
    assert sha256((source / 'bus_stop.hpp').read_bytes()).hexdigest() == (
        '18cb717a48729a4b596b3fe888d9e9dff233033b80a764dae4a3f2c363ccc579')
    original = (source / 'turtlebot3.cpp').read_bytes()
    assert sha256(original).hexdigest() == FIXED
    local = tmp_path / 'src/turtlebot3/turtlebot3.cpp'
    local.parent.mkdir(parents=True)
    local.write_bytes(original)
    assert PATCH.is_file(), 'the diagnostic USB observation patch is missing'
    subprocess.run(['git', 'apply', PATCH], cwd=tmp_path, check=True)
    code = local.read_text()
    # Compile the real read hook and the existing unsupported-write denial.
    assert 'dxl_slave.setReadCallbackFunc(read_stop_observation);' in code
    assert 'dxl_slave.addControlItem(stop_observation_addr, stop_observation);' in code
    start = code.index('static constexpr uint16_t stop_observation_addr')
    hook = code[start:code.index('\n#endif', start)]
    start = code.index('  if (item_addr != ADDR_CMD_VEL_LINEAR_X')
    denial = code[start:code.index('  switch(item_addr)', start)]
    from test_wire_packet import ARDUINO
    (tmp_path / 'Arduino.h').write_text(ARDUINO)
    (tmp_path / 'avr').mkdir()
    (tmp_path / 'avr/pgmspace.h').touch()
    probe = (HERE / 'wire_probe.cpp').read_text()
    wire = probe[:probe.index('// Obtain actual')].replace('#include "../continuous/driver_cycle.hpp"', '')
    wire += probe[probe.index('static Bytes packet('):probe.index('static std::vector<uint16_t> reads')]
    cpp = tmp_path / 'check.cpp'
    cpp.write_text(wire + r"""
#include <cstdio>
#include <utility/master.h>
#include "bus_stop.hpp"
using namespace bus_stop;
static Stop bus_fault;
static unsigned other_reads, locks;
static void wheel_status_read(uint16_t, uint8_t &, void *) { ++other_reads; }
static void lock_wheels() { ++locks; }
enum { ADDR_CMD_VEL_LINEAR_X=150, ADDR_CMD_VEL_ANGULAR_Z=170 };
""" + hook + r"""
static void command(uint16_t item_addr, uint8_t &dxl_err_code, void *) {
""" + denial + r"""
}
static Bytes request(uint8_t instruction, Bytes params, uint8_t error=0) {
  const auto frame = packet(instruction, params);
  usb.incoming.insert(usb.incoming.end(), frame.begin(), frame.end());
  assert(slave.processPacket());
  return status(error);
}
static void check(unsigned result, unsigned left, unsigned right) {
  auto data = request(DXL_INST_READ, {182,0,2,0});
  assert(data.size()==2 && data[0]==(left<<4 | result) && data[1]==(0xa0 | right));
  assert(unsigned(bus_fault.result())==result && unsigned(bus_fault.left())==left &&
         unsigned(bus_fault.right())==right);
}
int main(int argc, char **argv) {
  assert(argc==2);
  slave.begin();
  assert(slave.setID(ID_DXL_SLAVE));
  assert(slave.addControlItem(stop_observation_addr,stop_observation)==DXL_LIB_OK);
  uint32_t boot=0xb00;
  assert(slave.addControlItem(184,boot)==DXL_LIB_OK);
  slave.setReadCallbackFunc(read_stop_observation);
  slave.setWriteCallbackFunc(command);
  check(0,0,0);
  uint8_t error=DXL_ERR_ACCESS;
  read_stop_observation(182,error,nullptr);
  assert(!stop_observation && error==DXL_ERR_ACCESS);
  check(0,0,0);
  request(DXL_INST_WRITE, {182,0,0x5a,0xa5}, DXL_ERR_ACCESS);
  assert(locks==1 && stop_observation==0xa000);
  check(0,0,0);
  request(DXL_INST_WRITE, {183,0,0xa5});  // Partial item ignored by this SDK.
  check(0,0,0);
  assert(request(DXL_INST_READ, {182,0,1,0})==Bytes{0});
  assert(request(DXL_INST_READ, {184,0,4,0})==Bytes({0,11,0,0}) && other_reads==1);
  const char mode=argv[1][0];
  if(mode=='p') {bus_fault.inhibit_after_zero(1); check(6,0,0); return 0;}
  bus_fault.trip(1);
  check(1,0,0);
  assert(bus_fault.next(2)==Action::zero_pair);
  bus_fault.sent(3,mode!='f');
  if(mode=='f') {check(2,0,0); return 0;}
  assert(bus_fault.next(4)==Action::read_pair);
  Reading left{1,true,4,0,0}, right{2,true,4,0,0};
  if(mode=='b') left.velocity=right.velocity=1;
  if(mode=='i') left.valid=false;
  if(mode=='m') right={};
  if(mode=='n') {left={}; right={};}
  if(mode=='r') {left.goal=1; right.velocity=-1;}
  bus_fault.observe(mode=='t'?21:5,left,right);
  switch(mode) {
    case 'b': {
      check(9,4,4);
      // Single original SDK read including the already cached boot table.
      // The host retains its last nonzero request after command loss.
      slave.setFirmwareVersion(5);
      uint32_t model=2, phase=WheelStatus::inhibited, cmd=1;
      uint32_t motor=0x012d0406;  // mode 1, firmware 45, model 1030
      uint16_t timers=0x0505;
      assert(slave.addControlItem(2, model)==DXL_LIB_OK);
      assert(slave.addControlItem(112, phase)==DXL_LIB_OK);
      assert(slave.addControlItem(150, cmd)==DXL_LIB_OK);
      assert(slave.addControlItem(188, motor)==DXL_LIB_OK);
      assert(slave.addControlItem(192, motor)==DXL_LIB_OK);
      assert(slave.addControlItem(196, timers)==DXL_LIB_OK);
      const uint8_t length=argv[1][1]=='s'?188:198;
      const auto raw=request(DXL_INST_READ, {0,0,length,0});
      assert(raw.size()==length);
      assert(std::fwrite(raw.data(),1,length,stdout)==length);
      break;
    }
    case 't': check(3,0,0); break;
    case 'i': check(7,2,5); break;
    case 'm': check(8,5,1); break;
    case 'n': check(5,1,1); break;
    case 'r': check(9,3,4); break;
    case 'z': check(10,5,5); bus_fault.stray_packet(); check(4,0,0); break;
    default: assert(false);
  }
  assert(bus_fault.latched() && bus_fault.cut_required());
}
""")
    src = Path(os.environ['OPENCR_DXL_SRC']).resolve() / 'src'
    assert sha256((src / 'utility/slave.cpp').read_bytes()).hexdigest() == (
        '88e9cb0d698862cdd3436fa60f2159c12e8e0c849d356a5eff2c13c5074ec25e')
    binary = tmp_path / 'check'
    subprocess.run([
        'g++', '-std=c++17', '-D__OPENCR__', '-DMOVEIT_MOTOR_TIMER', '-fsanitize=undefined',
        '-fno-sanitize-recover=all', '-I', tmp_path, '-I', src, '-I', source, cpp,
        src / 'utility/slave.cpp', src / 'utility/port_handler.cpp',
        src / 'dxl_c/protocol.cpp', '-o', binary,
    ], cwd=tmp_path, check=True)
    for mode in ('prior', 'failed', 'timeout', 'invalid', 'missing', 'none', 'residual', 'zero'):
        subprocess.run([binary, mode], cwd=tmp_path, check=True, timeout=3)

    from stop_diagnostic import STOP_FIX_SHA256, decode
    for mode, size in (('bstand', 188), ('bfull', 198)):
        raw = subprocess.check_output([binary, mode], cwd=tmp_path, timeout=3)
        assert len(raw) == size
        report = decode(raw, 0, 0, opencr_sha256=STOP_FIX_SHA256)
        assert report['last_request_nonzero'] and report['zero_goals_observed']
        assert report['left'] == report['right'] == 'moving'
        assert report['state'] == 'unconfirmed' and not report['braking_verified']
        assert report['boot_diagnostic'] == 0xb00
        assert report['boot_config_matches'] is (True if size == 198 else None)
