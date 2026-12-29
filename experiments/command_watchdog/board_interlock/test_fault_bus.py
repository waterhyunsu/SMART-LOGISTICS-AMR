"""Probe the pinned DXL master and codec against in-memory ports only."""
import os
import subprocess
from pathlib import Path

import pytest


HERE = Path(__file__).resolve().parent
DXL = '89f1387f6973a4acf4911785d741db2b99afa2bb'
ARDUINO = r"""
#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>
inline uint32_t millis() { static uint32_t t=0; return ++t; }
enum {OUTPUT, LOW, HIGH};
inline void pinMode(int,int) { assert(false); }
inline void digitalWrite(int,int) { assert(false); }
inline int digitalRead(int) { assert(false); }
struct HardwareSerial {
  void begin(unsigned long) { assert(false); }
  void end() { assert(false); }
  void flush() { assert(false); }
  int available() { return 0; }
  int read() { return -1; }
  size_t write(uint8_t) { assert(false); }
  size_t write(uint8_t *,size_t) { assert(false); }
};
struct USBSerial : HardwareSerial {};
"""

PROBE = r"""
#include <utility/master.h>
#include "fault_bus.hpp"
struct Counter : DXLPortHandler {
  unsigned writes=0;
  void begin() override {setOpenState(true);}
  void end() override {assert(false);}
  int available() override {return 0;}
  int read() override {return -1;}
  size_t write(uint8_t) override {++writes; return 1;}
  size_t write(uint8_t *,size_t length) override {++writes; return length;}
};

int main() {
  Counter motor,host;
  motor.begin();
  host.begin();
  DYNAMIXEL::Master dxl(motor,2.0f);
  ParamForSyncWriteInst_t write{};
  write.id_count=2; write.addr=104; write.length=4;
  write.xel[0].id=1; write.xel[1].id=2;
  ParamForSyncReadInst_t read{};
  read.id_count=2; read.addr=104; read.length=32;
  read.xel[0].id=1; read.xel[1].id=2;
  RecvInfoFromStatusInst_t reply{};
  uint8_t id=0;
  fault_bus::Silence gate;
  assert(!gate.latched());
  // Positive controls. No incoming replies, but all three queries hit the wire.
  assert(dxl.syncWrite(write));
  assert(!dxl.syncRead(read,reply,10));
  assert(!dxl.ping(1,&id,1));
  assert(motor.writes==3);
  assert(gate.trip(dxl) && gate.latched());
  assert(host.getOpenState() && !motor.getOpenState());
  for (unsigned i=0;i<25;++i) {
    assert(!dxl.syncWrite(write));
    assert(!dxl.syncRead(read,reply,10));
    read.addr=64; read.length=1;
    write.addr=64; write.length=1;
    assert(!dxl.ping(1,&id,1));
    assert(dxl.read(1,98,1,&id,1)==-1);
    assert(!dxl.writeNoResp(1,64,&id,1));
    assert(motor.writes==3);
  }
  assert(gate.trip(dxl) && !motor.getOpenState());
  motor.begin();  // fault injection: an unwanted reopen before the next loop
  assert(!gate.trip(dxl) && !motor.getOpenState());
  assert(!gate.trip(dxl) && gate.latched() && !dxl.syncWrite(write));
  assert(motor.writes==3 && host.getOpenState());
}
"""


def test_motor_port(tmp_path):
    if not os.getenv('OPENCR_DXL_SRC'):
        pytest.skip('Set OPENCR_DXL_SRC to the pinned Dynamixel2Arduino checkout')
    root = Path(os.environ['OPENCR_DXL_SRC']).resolve()
    revision = subprocess.check_output(['git', '-C', root, 'rev-parse', 'HEAD'], text=True)
    changes = subprocess.check_output(
        ['git', '-C', root, 'status', '--porcelain', '--ignored', '--', 'src'])
    if revision.strip() != DXL or changes:
        raise ValueError('Expected clean pinned Dynamixel2Arduino source')
    src = root / 'src'
    (tmp_path / 'Arduino.h').write_text(ARDUINO)
    (tmp_path / 'avr').mkdir()
    (tmp_path / 'avr/pgmspace.h').write_text('// Native memory.\n')
    (tmp_path / 'probe.cpp').write_text(PROBE)
    subprocess.run([
        'g++', '-std=c++11', '-D__OPENCR__', '-Wall', '-Wextra', '-fsanitize=undefined',
        '-fno-sanitize-recover=all', '-I', tmp_path, '-I', HERE, '-I', src, 'probe.cpp',
        src / 'utility/master.cpp', src / 'utility/port_handler.cpp', src / 'dxl_c/protocol.cpp',
        '-o', 'probe',
    ], cwd=tmp_path, check=True)
    subprocess.run([tmp_path / 'probe'], cwd=tmp_path, check=True, timeout=3)
