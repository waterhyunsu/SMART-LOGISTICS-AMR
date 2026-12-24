"""Isolated tests. Only the opt-in timing test creates a fresh MockOpenCR PTY."""
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import time

import pytest


def compile_test(directory, source, *args):
    exe = directory / 'probe'
    subprocess.run(['g++', '-std=c++17', '-pthread', '-Wall', '-Wextra', '-Werror', '-pedantic',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all', *args,
                    Path(__file__).with_name(source), '-o', exe], check=True)
    return exe


@pytest.fixture(scope='module')
def leg(tmp_path_factory):
    return compile_test(tmp_path_factory.mktemp('leg'), 'leg_bench.cpp')


@pytest.mark.parametrize('end', ['confirmed', 'late', 'overrun', 'stall', 'silence'])
def test_virtual_leg(leg, end):
    ids = ['01'*16, 'fa'*24, '22'*16, 'map_1']
    commands = ['tick 1.2 0 0']*50
    if end == 'stall':
        commands += ['tick 1.2 .01 .07']*11  # one simulated wheel rounds to 0
    else:
        commands += [f'tick {1.2-i*.0015:.5f} .03 .02' for i in range(800)]
    if end == 'overrun':
        commands.append('tick 1.2 .03 0')
    if end != 'silence':
        commands += ['revoke']*65
    if end == 'late':
        commands.append('tick 0 .02 0')
    run = subprocess.run([leg, '--leg', *ids, '1.2'], input='\n'.join(commands),
                         text=True, capture_output=True, timeout=5)
    rows = list(map(json.loads, run.stdout.splitlines()))
    assert len(rows) == len(commands)
    for i, row in enumerate(rows, 1):
        assert row['tick'] == i and row['motion_authorized'] is False
        assert [row[k] for k in ('goal_id', 'status_gid', 'plan_id', 'revision')] == ids
    if end == 'confirmed':
        assert run.returncode == 0 and rows[-1]['state'] == 'confirmed'
        assert rows[-1]['distance_m'] == pytest.approx(1.2)
        assert all(row['linear_cm_s'] == 3 for row in rows[50:850])
        assert [r['state'] for r in rows[850:855]] == ['pending']*4 + ['confirmed']
    elif end == 'silence':
        assert run.returncode == 1 and rows[-1]['state'] == 'pending'
    else:
        assert run.returncode == 1 and rows[-1]['state'] == 'fault'
        assert rows[-1]['linear_cm_s'] == rows[-1]['angular_centirad_s'] == 0


@pytest.fixture(scope='module')
def worker(tmp_path_factory):
    if os.getenv('MOVEIT_TEST_GUARD_PTY') != '1':
        pytest.skip('opt-in Jazzy PTY timing test')
    names = ('action_msgs unique_identifier_msgs geometry_msgs nav_msgs sensor_msgs std_msgs '
             'builtin_interfaces rmw rcutils rosidl_runtime_cpp rosidl_runtime_c '
             'rosidl_typesupport_interface').split()
    return compile_test(tmp_path_factory.mktemp('worker'), 'leg_worker_test.cpp',
                        *(f'-I/opt/ros/jazzy/include/{n}' for n in names))


def exchange(board, request, lose_ack):
    # Use only this fixture's fresh slave. The C++ process never gets a port
    # path, file descriptor for the PTY, or arbitrary register access.
    from experiments.command_watchdog.mock_opencr import _crc, _HEADER, _ID, _MARK, _status
    if request == b'r':
        body = struct.pack('<BHH', 2, 10, 140)
    else:
        assert len(request) == 24 and not any(request[4:20])
        body = struct.pack('<BH', 3, 150) + request
    body = body.replace(_MARK, _MARK + b'\xfd')
    packet = _HEADER + struct.pack('<BH', _ID, len(body)+2) + body
    packet += struct.pack('<H', _crc(packet))
    assert os.write(board._slave, packet) == len(packet)
    if lose_ack:
        assert not select.select([board._slave], [], [], .025)[0]
        return b'\x00'
    reply = b''
    while len(reply) < 7 or len(reply) < 7 + struct.unpack_from('<H', reply, 5)[0]:
        assert select.select([board._slave], [], [], .05)[0]
        reply += os.read(board._slave, 512)
    data = reply[9:-2].replace(_MARK + b'\xfd', _MARK)
    assert reply == _status(data)
    return data if request == b'r' else b'\x01'


@pytest.mark.parametrize('mode', [
    'normal', 'gap', 'busy', 'interlock', 'silence', 'close', 'ack-loss', 'late',
    'stale-first', 'cancel-wait', 'missing', 'cached',
])
def test_worker(worker, mode):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with MockOpenCR() as board, host, child:
        host.settimeout(3.)
        with subprocess.Popen([worker, mode], stdin=child, stderr=subprocess.PIPE, text=True) as p:
            child.close()
            reads = 0
            lost = False
            started = time.monotonic()
            while request := host.recv(256):
                assert time.monotonic() - started < 8.
                reads += request == b'r'
                if mode == 'interlock' and reads == 11:
                    board.set_mock_torque(False)
                lose = mode == 'ack-loss' and reads >= 10 and not any(request) and not lost
                if lose:
                    board.drop_next_stop_ack = True
                    lost = True
                host.sendall(exchange(board, request, lose))
            assert p.wait(timeout=2.) == 0, p.stderr.read()
        assert lost == (mode == 'ack-loss')
        active = [i for i, (_, v, w) in enumerate(board.commands) if v or w]
        if mode == 'stale-first':
            assert board.commands and not active
            return
        assert active and min(active) >= 7 and max(active) + 1 < len(board.commands)
        assert len(active) == (56 if mode == 'normal' else 3)
        assert all((v, abs(w)) == (3, 4) for _, v, w in board.commands[min(active):max(active)+1])
        first_zero = board.commands[max(active)+1][0]
        if mode == 'normal':
            assert first_zero - board.commands[min(active)][0] > 1.
            stopped = sum(t > first_zero and not any(wheels) for t, *wheels in board.wheels)
            assert stopped >= 4
        if mode == 'silence':
            assert first_zero - board.commands[max(active)][0] < .18
