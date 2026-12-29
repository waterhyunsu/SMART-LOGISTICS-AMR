"""Opt-in BENCH instrumentation. Only scratch copies are compiled."""
import json
import os
from pathlib import Path
import select
import shutil
import struct
import subprocess
import time
from threading import Event

import pytest

from experiments.command_watchdog import mock_opencr
from experiments.command_watchdog.continuous.test_leg_worker import jazzy
from experiments.command_watchdog.stage_driver import replace, stage

HERE = Path(__file__).resolve().parent
CONT = HERE.parents[1] / 'continuous'


@pytest.fixture(scope='module')
def traced_worker(tmp_path_factory):
    if os.getenv('MOVEIT_TEST_SDK_LEG') != '1':
        pytest.skip('opt-in staged SDK PTY only')
    tmp = tmp_path_factory.mktemp('c80')
    driver = tmp / 'node'
    stage(Path(os.environ['TB3_SOURCE']), driver)
    wrapper = driver / 'src/dynamixel_sdk_wrapper.cpp'
    for method, data in [('read', 'data_basket'), ('write', 'data')]:
        begin = f'dxl_comm_result = packetHandler_->{method}TxRx('
        end = f'    {data},\n    &dxl_error);'
        replace(wrapper, begin, 'const auto started = c80::now();\n  ' + begin)
        replace(wrapper, end, end + f'''
  c80::record("{method}", started, address, length, dxl_comm_result, dxl_error, {data});''')
    tx = 'packetHandler_->writeTxOnly(portHandler_, id, address, length, data);'
    replace(wrapper, tx, f'''const auto started = c80::now();
      const int sent = {tx}
      c80::record("tx_only", started, address, length, sent, -1);''')

    # Quoted includes resolve these copies first. Do not change #69 in the tree.
    for name in ('leg_worker_test.cpp', 'sdk_leg.hpp', 'leg_worker.hpp',
                 'local_link.hpp', 'driver_cycle.hpp'):
        shutil.copyfile(CONT / name, tmp / name)
    residual = 'throw std::invalid_argument("residual board command");'
    replace(tmp / 'sdk_leg.hpp', residual,
            '{ c80::record("residual", c80::now(), address); ' + residual + ' }')
    replace(tmp / 'driver_cycle.hpp', 'last_ack_ = completed;',
            'last_ack_ = completed; c80::record("accepted", completed.mono);')
    grant = 'metadata.manual = Approval{leg.goal_id, t.mono, leg.plan_id};'
    replace(tmp / 'leg_worker_test.cpp', grant,
            '{ ' + grant + ' c80::record("grant", c80::now()); }')
    if os.getenv('MOVEIT_TEST_JAZZY_SDK') == '1':
        sdk = Path('/opt/ros/jazzy')
        library = [sdk / 'lib/libdynamixel_sdk.so']
    else:
        sdk = Path(os.environ['DXL_CPP']).resolve()
        lib = sdk / 'build/linux64'
        library = [f'-L{lib}', f'-Wl,-rpath,{lib}', '-ldxl_x64_cpp']
    binary = tmp / 'probe'
    subprocess.run([
        'g++', '-std=c++17', '-pthread', '-Wall', '-Wextra', '-Werror', '-pedantic',
        '-fsanitize=undefined', '-fno-sanitize-recover=all', '-DMOVEIT_SDK_PTY',
        '-include', HERE / 'trace.hpp', *jazzy(), f'-I{CONT}',
        f'-I{driver}/include', f'-isystem{sdk}/include',
        tmp / 'leg_worker_test.cpp', wrapper, *library,
        '-L/opt/ros/jazzy/lib', '-lrcutils', '-o', binary,
    ], check=True)
    return binary


@pytest.fixture
def evidence_dir(tmp_path, request):
    base = Path(os.environ.get('C80_RESULTS', tmp_path))
    folder = base / request.node.name
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    return folder


def host_events(path):
    rows = []
    last_ack = None
    for line in path.read_text().splitlines():
        op, start, end, addr, size, rc, error, image = line.split()
        row = dict(op=op, start_ns=int(start), end_ns=int(end), addr=int(addr),
                   length=int(size), rc=int(rc), error=int(error), command_hex=image)
        if op in ('read', 'write', 'tx_only'):
            row['ack_age_ms'] = None if last_ack is None else (int(end) - last_ack) / 1e6
        if op == 'accepted':
            last_ack = int(start)
        rows.append(row)
    return rows


class Wire(mock_opencr.MockOpenCR):
    """Record the PTY boundary separately from delivery to the model and SDK."""
    mode = 'open'

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.packets = []
        self.zero_seen = Event()

    def mark_cut(self, mode):
        self.cut_ns = time.monotonic_ns()
        self.mode = mode

    def _handle(self, instruction, params):
        seen = time.monotonic_ns()
        mode = self.mode
        addr = struct.unpack_from('<H', params)[0]
        read = instruction == 2
        data = params[2:]
        size = struct.unpack('<H', data)[0] if read else len(data)
        op = 'read' if read else 'write'
        if instruction == 3 and addr == 150 and size == 24:
            op = 'motion' if any(data) else 'zero'
        if instruction == 3 and addr == 19:
            op = 'heartbeat'
        delivered = mode != 'cut'
        received = time.monotonic_ns() if delivered else None
        reply = super()._handle(instruction, params) if delivered else None
        row = dict(mode=mode, wire_ns=seen, op=op, addr=addr, length=size,
                   board_rx_ns=received, reply_ns=None, model_velocity=self._velocity)
        # Same select/write as MockOpenCR._serve. Returning None prevents double TX.
        if reply and mode != 'no_reply' and select.select([], [self._master], [], .05)[1]:
            row['reply_start_ns'] = time.monotonic_ns()
            if os.write(self._master, reply) == len(reply):
                row['reply_ns'] = time.monotonic_ns()
        self.packets.append(row)
        if op == 'zero' and mode in ('cut', 'no_reply'):
            self.zero_seen.set()
        return None

    def save(self, path):
        rows = host_events(path) if path.exists() else []
        # Preserve both timelines, even on error. A reply write does not prove receipt.
        trace = dict(clock='CLOCK_MONOTONIC', host=rows, wire=self.packets,
                     cut_ns=getattr(self, 'cut_ns', None), tick11_ns=getattr(self, 'tick11_ns', None),
                     model_stop_s=self.firmware_stops, actual_wheel_stop='unmeasured')
        path.with_suffix('.json').write_text(json.dumps(trace))
        return rows
