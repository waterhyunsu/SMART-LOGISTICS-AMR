"""Exercise the pinned DXL wire decoder with in-memory USB endpoints only."""

import os
import subprocess
from pathlib import Path

import pytest


HERE = Path(__file__).resolve().parent
DXL = '89f1387f6973a4acf4911785d741db2b99afa2bb'

# No device files, clocks, GPIO or Arduino libraries. The real USB port handler
# reads the incoming bytes. Only the CDC FIFO is replaced on the output side.
ARDUINO = r"""
#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>
#include <deque>
enum {OUTPUT, LOW, HIGH};
inline void pinMode(int, int) { assert(false); }
inline void digitalWrite(int, int) { assert(false); }
inline int digitalRead(int) { assert(false); }
struct HardwareSerial {
  std::deque<uint8_t> incoming;
  void begin(unsigned long) {}
  void end() {}
  void flush() { assert(false); }
  int available() { return static_cast<int>(incoming.size()); }
  int read() {
    const auto byte = incoming.front();
    incoming.pop_front();
    return byte;
  }
  size_t write(uint8_t) { assert(false); }
  size_t write(uint8_t *, size_t) { assert(false); }
};
struct USBSerial : HardwareSerial {};
"""


@pytest.fixture(scope='module')
def wire_probe(tmp_path_factory):
    if not os.getenv('OPENCR_DXL_SRC'):
        pytest.skip('Set OPENCR_DXL_SRC to the pinned Dynamixel2Arduino checkout')
    root = Path(os.environ['OPENCR_DXL_SRC']).resolve()
    revision = subprocess.check_output(['git', '-C', root, 'rev-parse', 'HEAD'], text=True)
    changes = subprocess.check_output(
        ['git', '-C', root, 'status', '--porcelain', '--ignored', '--', 'src'])
    if revision.strip() != DXL or changes:
        raise ValueError('Expected clean pinned Dynamixel2Arduino source')
    src = root / 'src'
    folder = tmp_path_factory.mktemp('wire_packet')
    (folder / 'Arduino.h').write_text(ARDUINO)
    (folder / 'avr').mkdir()
    (folder / 'avr/pgmspace.h').write_text('// Native memory.\n')
    binary = folder / 'wire_probe'
    subprocess.run([
        'g++', '-std=c++17', '-D__OPENCR__', '-DMOVEIT_MOTOR_TIMER', '-Wall', '-Wextra',
        '-fsanitize=undefined', '-fno-sanitize-recover=all', '-I', folder, '-I', src,
        HERE / 'wire_probe.cpp', src / 'utility/slave.cpp', src / 'utility/port_handler.cpp',
        src / 'dxl_c/protocol.cpp', '-o', binary,
    ], cwd=folder, check=True)
    return binary


@pytest.mark.parametrize('case', [
    'read', 'write', 'fragment', 'queued', 'bad_crc', 'reject',
    'read_full', 'write_full', 'disconnect', 'short_write',
    'echo_exact', 'echo_stuffed', 'echo_wide_left', 'echo_wide_right',
    'echo_partial', 'echo_fragment', 'echo_crc', 'echo_broadcast', 'echo_other_id',
    'echo_read_ahead', 'echo_queued_zero', 'echo_stale', 'echo_prefix', 'echo_mismatch',
])
def test_wire_protocol(wire_probe, case):
    subprocess.run([wire_probe, case], cwd=wire_probe.parent, check=True, timeout=3)
