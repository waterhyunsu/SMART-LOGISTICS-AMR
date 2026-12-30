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


def compile_test(directory, source, *args, link=()):
    exe = directory / 'probe'
    subprocess.run(['g++', '-std=c++17', '-pthread', '-Wall', '-Wextra', '-Werror', '-pedantic',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all', *args,
                    Path(__file__).with_name(source), *link, '-o', exe], check=True)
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
    return compile_test(tmp_path_factory.mktemp('worker'), 'leg_worker_test.cpp',
                        '-DMOVEIT_FIELD_INPUT_ACK', *jazzy())


@pytest.mark.parametrize('case,last', [
    ('expiry', 28), ('stuck', 105), ('early', 5), ('reconnect', 28),
    ('premature', 6), ('bench', 6), ('unapproved', 28), ('zero', 28),
])
def test_lease_release(worker, case, last):
    """Exercise the socket handoff with a memory-only board and no physical output."""
    from experiments.classroom_prep.real_field.budget_bench import estimate

    mode = 'BENCH' if case == 'bench' else 'REAL'
    goal, plan, gid = '01'+'00'*15, '02'+'00'*15, (b'n'*16).hex()
    distance, duration = estimate(1.2)
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child, subprocess.Popen([worker, 'lease-'+case], stdin=child) as proc:
        child.close()
        host.settimeout(2.)

        def request(msg):
            host.sendall(msg.encode())
            return host.recv(512).decode()

        bind = f'bind {mode} {goal} {gid} {plan} synthetic 1.2 {distance} {duration}'
        assert request(bind) == f'bound {mode}'
        if mode == 'REAL':
            assert request('preflight 1') == 'ready'
        # Normally five unapproved zeros, then the grant and a post-grant zero.
        # Cancel before the grant to check that no lease expiry can be inferred.
        active = 2 if case == 'unapproved' else 10 if case == 'zero' else 7
        last += active - 2
        for seq in range(1, active+1):
            time.sleep(.02)
            reply = request(f'tick {seq} {time.monotonic_ns()} 1.2')
            if case == 'zero' and seq == 10:
                state, index, zero, read, checked, written, x, w = reply.split()
                assert (state, index, x, w) == ('stopping', '10', '0', '0')
                assert int(read) <= int(zero) and zero == checked == written
                continue
            assert reply.startswith(f'pending {seq} ')
            # Baseline plus four still reads. Approval is consumed on tick 6.
            assert reply.endswith(' armed_input') == (mode == 'REAL' and seq == 5)
        host.sendall(b'revoke')
        # Four fresh wheel samples confirm the stop after revocation. The stuck
        # case keeps delivering valid wheel evidence for over two seconds.
        for seq in range(active+1, last+1):
            time.sleep(.02)
            reply = request(f'stop {seq}')
            if case == 'zero':
                assert reply.split()[2] == zero
            assert 'armed_input' not in reply
            if seq == last and case in ('early', 'reconnect'):
                assert reply == ''
                break
            state = 'confirmed' if seq >= active+4 else 'pending'
            assert reply.startswith(f'{state} {seq} ')
        else:
            expected = 'released' if case in ('expiry', 'bench', 'zero') else ''
            assert request(f'release {last}') == expected
        assert proc.wait(timeout=2) == (0 if case in ('expiry', 'bench', 'zero') else 3)


def jazzy():
    names = ('action_msgs unique_identifier_msgs geometry_msgs nav_msgs sensor_msgs std_msgs '
             'builtin_interfaces rmw rcutils rosidl_runtime_cpp rosidl_runtime_c '
             'rosidl_typesupport_interface').split()
    return [f'-I/opt/ros/jazzy/include/{n}' for n in names]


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
    started = time.monotonic()
    while len(reply) < 7 or len(reply) < 7 + struct.unpack_from('<H', reply, 5)[0]:
        if not select.select([board._slave], [], [], .05)[0]:
            pytest.fail(f'PTY reply timeout: request={len(request)}B received={len(reply)}B '
                        f'elapsed={(time.monotonic()-started)*1000:.1f}ms '
                        f'reads={len(board.wheels)} writes={len(board.commands)}')
        reply += os.read(board._slave, 512)
    data = reply[9:-2].replace(_MARK + b'\xfd', _MARK)
    assert reply == _status(data)
    return data if request == b'r' else b'\x01'


@pytest.mark.parametrize('mode', [
    'post', 'near', 'blind', 'foreign-command', 'foreign-goal', 'late-nav',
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
        check_writes(board, mode)


def check_writes(board, mode):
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


@pytest.fixture(scope='module')
def sdk_build(tmp_path_factory):
    if os.getenv('MOVEIT_TEST_SDK_LEG') != '1':
        pytest.skip('opt-in single-writer staged SDK PTY test')
    from experiments.command_watchdog.stage_driver import stage
    tmp = tmp_path_factory.mktemp('single_writer')
    driver = tmp/'node'
    stage(Path(os.environ['TB3_SOURCE']), driver)
    if os.getenv('MOVEIT_TEST_JAZZY_SDK') == '1':
        # Use the robot's installed Jazzy SDK with a synthetic PTY only.
        sdk = Path(os.environ.get('MOVEIT_JAZZY_SDK_PREFIX', '/opt/ros/jazzy'))
        library = [sdk/'lib/libdynamixel_sdk.so']
    else:
        sdk = Path(os.environ['DXL_CPP']).resolve()
        lib = sdk/'build/linux64'
        library = [f'-L{lib}', f'-Wl,-rpath,{lib}', '-ldxl_x64_cpp']
    return lambda source, *flags: compile_test(
        tmp_path_factory.mktemp('sdk_bin'), source, '-DMOVEIT_SDK_PTY', *flags, *jazzy(),
        f'-I{driver}/include', f'-isystem{sdk}/include',
        link=[driver/'src/dynamixel_sdk_wrapper.cpp', *library, '-L/opt/ros/jazzy/lib', '-lrcutils'])


@pytest.fixture(scope='module')
def staged_worker(sdk_build):
    return sdk_build('leg_worker_test.cpp')


@pytest.fixture(scope='module')
def timer_worker(sdk_build):
    return sdk_build('leg_worker_test.cpp', '-DMOVEIT_MOTOR_TIMER')


@pytest.mark.parametrize('case', [
    'ok', 'unapproved', 'early', 'foreign', 'residual', 'reconnect', 'stop', 'queued',
    'zero-loss', 'echo-loss', 'repeat', 'wrong-id', 'post-zero-loss', 'bench',
])
def test_timer_echo(timer_worker, case):
    """Exercise the REAL policy in the PTY-only binary with synthetic observations."""
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    from experiments.classroom_prep.real_field.budget_bench import estimate

    event = 0xfedcba98
    writes = []
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)

    class TimerBoard(MockOpenCR):
        def _handle(self, instruction, params):
            seq = len(self.wheels)
            if instruction == 2:
                seq += 1
                phase = {8: 7, 9: 1, 10: 2}.get(seq, 0)
                if seq == 8 and case == 'foreign':
                    phase = 1
                if seq == 9 and case == 'repeat':
                    phase = 7
                number = event - int(seq == 9 and case == 'wrong-id')
                struct.pack_into('<II', self._memory, 112, 0x4d570200 + phase,
                                 number if phase else 0)
                if seq == 8 and case == 'residual':
                    self._memory[173] = 1
                if seq == 8 and case == 'reconnect':
                    self._memory[19] ^= 1
                if (seq, case) in ((8, 'zero-loss'), (9, 'post-zero-loss')):
                    self.drop_next_stop_ack = True
            if instruction == 3:
                address = struct.unpack_from('<H', params)[0]
                writes.append((seq, address, params[2:]))
                if seq == 8 and case == 'queued' and address == 19:
                    host.sendall(b'revoke')
                if address == 144 and case == 'echo-loss':
                    return None
            return super()._handle(instruction, params)

    mode = 'BENCH' if case == 'bench' else 'REAL'
    goal, plan, gid = '01'+'00'*15, '02'+'00'*15, (b'n'*16).hex()
    distance, duration = estimate(1.2)
    echoed = case in ('ok', 'echo-loss', 'repeat', 'wrong-id', 'post-zero-loss')
    with TimerBoard() as board, host, child, subprocess.Popen(
            [timer_worker, 'echo-'+case], stdin=board._slave, stdout=child) as proc:
        child.close()
        host.settimeout(2.)

        def request(msg):
            host.sendall(msg.encode())
            return host.recv(512).decode()

        bind = f'bind {mode} {goal} {gid} {plan} synthetic 1.2 {distance} {duration}'
        assert request(bind) == f'bound {mode}'
        if mode == 'REAL':
            assert request('preflight 1') == 'ready'
        last = 10 if case == 'ok' else 9 if echoed and case != 'echo-loss' else 8
        for seq in range(1, last+1):
            if seq == 8 and case == 'stop':
                host.sendall(b'revoke')
            time.sleep(.02)
            reply = request(f'stop {seq}' if seq == 8 and case == 'stop' else
                            f'tick {seq} {time.monotonic_ns()} 1.2')
            if seq == last and case not in ('ok', 'bench'):
                assert not reply
            else:
                assert reply.startswith(f'pending {seq} ')
        if case == 'ok':
            host.sendall(b'revoke')
            for seq in range(11, 38):
                time.sleep(.02)
                assert request(f'stop {seq}')
            assert request('release 37') == 'released'
        elif case == 'bench':
            host.shutdown(socket.SHUT_WR)
        assert proc.wait(timeout=2) == (0 if case == 'ok' else 3)
        assert all(addr in (19, 144, 150) for _, addr, _ in writes)
        assert [(seq, data) for seq, addr, data in writes if addr == 144] == (
            [(8, struct.pack('<I', event))] if echoed else [])
        if echoed:
            assert [(addr, data) for seq, addr, data in writes if seq == 8][:3] == [
                (150, bytes(24)), (19, b'\x03'), (144, struct.pack('<I', event))]
        assert [seq for seq, addr, data in writes if addr == 150 and any(data)] == (
            [10] if case == 'ok' else [])
        if case == 'unapproved':
            assert not board.heartbeats


def test_stationary_link(sdk_build):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    from experiments.classroom_prep.real_field.local_watchdog import inspect_stationary
    binary = sdk_build('stationary_link.cpp')
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with MockOpenCR() as board, host, child, subprocess.Popen(
            [binary], stdin=board._slave, stdout=child) as proc:
        child.close()
        assert inspect_stationary(host, mode='BENCH')[0] == 120
        assert proc.wait(timeout=2) == 0
        assert not board.commands


@pytest.mark.parametrize('mode', [
    'post', 'near', 'blind', 'foreign-command', 'foreign-goal', 'late-nav',
    'normal', 'gap', 'missing', 'cached', 'late', 'stale-first', 'silence', 'close', 'ack-loss',
])
def test_single_writer(staged_worker, mode):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    with MockOpenCR() as board:
        with subprocess.Popen([staged_worker, mode], stdin=board._slave,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as child:
            try:
                if mode == 'ack-loss':
                    deadline = time.monotonic() + 3
                    while not any(v or w for _, v, w in board.commands):
                        assert child.poll() is None and time.monotonic() < deadline
                        time.sleep(.002)
                    board.drop_next_stop_ack = True
                output, _ = child.communicate(timeout=6)
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
        assert child.returncode == 0, output
        assert not board.drop_next_stop_ack
        check_writes(board, mode)


@pytest.mark.parametrize('case', ['normal', 'host_kill', 'disconnect', 'slow', 'late', 'wrong_plan', 'seq', 'wrong_mode', 'bad_echo', 'debug', 'lost_motor', 'lost_lease', 'residual', 'foreign_idle'])
def test_local_link(staged_worker, case):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    from experiments.classroom_prep.real_field.budget_bench import LegBudget, estimate
    from experiments.classroom_prep.real_field.planned_driver import Binding, Heartbeat
    from experiments.classroom_prep.real_field.local_watchdog import LocalWatchdog

    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    leg = LegBudget('01'+'00'*15, '02'+'00'*15, 'other' if case == 'wrong_plan' else 'synthetic',
                    1.2, *estimate(1.2), time.monotonic())
    binding = Binding(leg, b'n'*16)
    with MockOpenCR(model_heartbeat=case == 'host_kill') as board, host, child, subprocess.Popen(
            [staged_worker, 'slow-link' if case == 'slow' else 'link'], stdin=board._slave, stdout=child) as proc:
        child.close()
        port = LocalWatchdog(host, mode='REAL' if case == 'wrong_mode' else 'BENCH')
        try:
            if case in ('wrong_plan', 'wrong_mode'):
                assert not port.bind(binding)
                assert proc.wait(timeout=2) == 3
                assert not any(v or w for _, v, w in board.commands)
                return
            assert port.bind(binding)
            if case == 'foreign_idle':
                assert port.exchange(Heartbeat(binding, 1, time.monotonic(), 1.2, (0., 0.)))
                time.sleep(.02)
                board._memory[19] ^= 1  # another writer, link flag still down
                assert port.exchange(Heartbeat(binding, 2, time.monotonic(), 1.2, (0., 0.))) is None
                assert proc.wait(timeout=2) == 3
                assert not board.heartbeats and not any(v or w for _, v, w in board.commands)
                return
            if case == 'residual':
                board._memory[150] = 1
                assert port.exchange(Heartbeat(binding, 1, time.monotonic(), 1.2, (0., 0.))) is None
                assert proc.wait(timeout=2) == 3
                assert not board.heartbeats and not any(v or w for _, v, w in board.commands)
                return
            for seq in range(1, 11):
                # Even a constant observed zero cannot drive this test's independent source.
                beat = Heartbeat(binding, seq, time.monotonic(), 1.2, (0., 0.))
                report = port.exchange(beat)
                assert report and report.seq == seq and report.state == 'pending', seq
                time.sleep(.02)
                assert len(board.heartbeats) == max(0, seq-5)
            if case == 'host_kill':
                # Only a virtual SDK worker. Stop all host writes mid-drive.
                assert all(board._velocity)
                proc.kill()
                assert proc.wait(timeout=2) < 0
                last = board.commands[-1]
                assert any(last[1:])
                deadline = time.monotonic() + 1.
                while not board.firmware_stops and time.monotonic() < deadline:
                    time.sleep(.01)
                assert len(board.firmware_stops) == 1
                assert .5 <= board.firmware_stops[0] - board.heartbeats[-1] < .65
                assert board._velocity == (0, 0)
                assert board.commands[-1] == last and len(board.heartbeats) == 5
                # Same board, fresh process. A stopped motor can still have a
                # nonzero command register. Rebinding must not renew that command.
                before = len(board.commands)
                assert any(board._memory[150:154])
                new_host, peer = socket.socketpair(type=socket.SOCK_SEQPACKET)
                with new_host, peer, subprocess.Popen(
                        [staged_worker, 'link'], stdin=board._slave, stdout=peer) as retry:
                    peer.close()
                    fresh = LocalWatchdog(new_host, mode='BENCH')
                    assert fresh.bind(binding)
                    assert fresh.exchange(Heartbeat(binding, 1, time.monotonic(), 1.2, (0., 0.))) is None
                    assert retry.wait(timeout=2) == 3
                assert not any(v or w for _, v, w in board.commands[before:])
                assert len(board.heartbeats) == 5 and board._velocity == (0, 0)
                return
            if case in ('bad_echo', 'debug', 'lost_motor', 'lost_lease'):
                if case == 'bad_echo':
                    board._memory[19] ^= 1
                elif case == 'debug':
                    board._memory[14] = 1
                elif case == 'lost_motor':
                    board._memory[148] = 0
                else:
                    board.heartbeats[-1] -= 1
                assert port.exchange(Heartbeat(binding, 11, time.monotonic(), 1.2, (0., 0.))) is None
            elif case == 'disconnect':
                port.close()
            elif case == 'slow':
                assert port.exchange(Heartbeat(binding, 11, time.monotonic(), 1.2, (0., 0.))) is None
            elif case == 'seq':
                assert port.exchange(beat) is None
            elif case == 'late':
                assert port.exchange(Heartbeat(binding, 11, time.monotonic()-.2, 1.2, (0., 0.))) is None
            else:
                port.revoke(leg.goal_id)
                for seq in range(11, 15):
                    time.sleep(.02)
                    report = port.stopped(binding, seq)
                    assert report and report.state == ('confirmed' if seq == 14 else 'pending')
                assert port.release(binding)
            assert proc.wait(timeout=2) == (0 if case == 'normal' else 3)
            assert len(board.heartbeats) == 5
            check_writes(board, 'close')
        finally:
            port.close()


def test_planned_driver_to_worker(staged_worker):
    from types import SimpleNamespace
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    from experiments.classroom_prep.real_field.local_watchdog import LocalWatchdog
    from experiments.classroom_prep.real_field.planned_driver import PlannedDriver, Progress
    from experiments.classroom_prep.real_field.progress import ProgressFrame, PlanUpdate

    goal, plan = '01'+'00'*15, '02'+'00'*15
    ticket = SimpleNamespace(goal_uuid=goal, map_revision='synthetic')
    path = ((0., 0.), (1.2, 0.))
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with MockOpenCR() as board, host, child, subprocess.Popen(
            [staged_worker, 'link'], stdin=board._slave, stdout=child) as proc:
        child.close()
        port = LocalWatchdog(host, mode='BENCH')
        driver = PlannedDriver(port, lambda a, b: True, clock=time.monotonic)
        try:
            initial = time.monotonic()
            update = PlanUpdate(goal, plan, 'synthetic', initial, path)
            for i in range(1, 11):
                stamp = time.monotonic()
                pose = (0., 0., 0.)
                cmd = (0., 0.) if i < 8 else (.03, .04)
                frame = ProgressFrame(goal, plan, 'synthetic', initial, i, stamp, pose,
                                      i, stamp, cmd, pose[:2])
                assert driver.prepare(Progress(frame, update if i == 1 else None),
                                      ticket, pose, (1.2, 0., 0.), (plan, path, initial))
                accepted = driver.bind(goal, b'n'*16) if i == 1 else driver.advance()
                assert accepted, (i, time.monotonic() - stamp, len(board.wheels),
                                  len(board.commands), proc.poll())
                time.sleep(.02)
            driver.revoke(goal)
            for _ in range(4):
                time.sleep(.02)
                assert driver.observe_stop()
            assert driver.release(goal)
            assert proc.wait(timeout=2) == 0
            check_writes(board, 'close')
        finally:
            port.close()


def test_release_snapshot(tmp_path):
    subprocess.run([compile_test(tmp_path, 'release_snapshot_test.cpp')], check=True, timeout=3)


def missing_wheel_samples(commands, wheels):
    """Count adjacent moving writes without an intervening read, as in #68."""
    reads = iter(t for t, *_ in wheels)
    current = next(reads, None)
    previous = None
    missing = 0
    for stamp, linear, angular in commands:
        if not (linear or angular):
            continue
        if previous is not None:
            while current is not None and current <= previous:
                current = next(reads, None)
            missing += current is None or current >= stamp
        previous = stamp
    return missing


def test_missing_wheel_samples():
    writes = [(1, 3, 0), (2, 3, 0), (3, 0, 10), (4, 0, 0)]
    assert missing_wheel_samples(writes, []) == 2
    assert missing_wheel_samples(writes, [(1,), (2,), (3,)]) == 2
    assert missing_wheel_samples(writes, [(1.1,), (1.5,), (2.7,)]) == 0
    assert missing_wheel_samples(writes, [(1.5,), (4.1,)]) == 1


@pytest.mark.skipif(os.getenv('MOVEIT_TEST_TWO_LEGS') != '1', reason='~110s PTY endurance trial')
def test_two_pty_legs(staged_worker):
    """Fresh PTY per leg, nominal turnaround pose. No localization or Nav2."""
    _pty_pair(staged_worker, split=False)


@pytest.mark.skipif(os.getenv('MOVEIT_TEST_TWO_LEGS') != '1', reason='~115s PTY endurance trial')
def test_split_pty_legs(staged_worker):
    """Two independent mock starts with a half-turn at the end of each."""
    _pty_pair(staged_worker, split=True)


def _pty_pair(staged_worker, *, split):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    for direction in (('split-out75', 'split-back75') if split else ('out75', 'back75')):
        with MockOpenCR(waffle_geometry=True) as board:
            proc = subprocess.run([staged_worker, direction], stdin=board._slave,
                                  timeout=105, text=True, capture_output=True)
            missing = missing_wheel_samples(board.commands, board.wheels)
            if proc.returncode or missing:
                pytest.fail(f'{direction} exit={proc.returncode} missing_reads={missing}\n{proc.stderr}')
            moving = [i for i, (_, v, w) in enumerate(board.commands) if v or w]
            assert moving[0] >= 7
            from itertools import groupby
            phases = [key for key, _ in groupby((v, w) for _, v, w in
                                                board.commands[moving[0]:moving[-1]+1])]
            if split:
                assert phases == [(3, 0), (0, 10)]
                assert 55 < board.commands[moving[-1]+1][0] - board.commands[0][0] < 90
            else:
                assert phases == ([(3, 0)] if direction == 'out75' else [(0, 10), (3, 0), (0, 10)])
            end = board.commands[moving[-1]+1][0]
            straight = sum(b[0] - a[0] for a, b in zip(board.commands, board.commands[1:])
                           if a[1] == 3)
            assert 24 < straight < 26
            assert sum(t > end and not any(pair) for t, *pair in board.wheels) >= 4


def test_stationary_creep(sdk_build):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    from experiments.classroom_prep.real_field.local_watchdog import inspect_stationary

    class Creep(MockOpenCR):
        def _update_wheels(self, now):
            self._position[1] += 1  # zero velocity register, slowly changing encoder
            super()._update_wheels(now)

    binary = sdk_build('stationary_link.cpp')
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with Creep() as board, host, child, subprocess.Popen(
            [binary], stdin=board._slave, stdout=child) as proc:
        child.close()
        with pytest.raises(ValueError, match='missing stationary response'):
            inspect_stationary(host, mode='BENCH')
        assert proc.wait(timeout=2) == 6
        assert len(board.wheels) == 4 and not board.commands


def test_virtual_out_and_back_75cm(leg):
    """Compare PTY phases against the same DriverCycle under a fixed 50 ms clock."""
    for returning in (False, True):
        ids = ['03'*16 if returning else '01'*16, 'fa'*24,
               '04'*16 if returning else '02'*16, 'map_1']
        # Independent legs. Rotation is 0.10 rad/s for 31.4 s per half-turn.
        commands = ['tick .75 0 0'] * 8
        if returning:
            commands += ['tick .75 0 .10'] * 628
        commands += [f'tick {.75-i*.0015:.5f} .03 0' for i in range(500)]
        if returning:
            commands += ['tick 0 0 .10'] * 628
        commands += ['revoke'] * 6
        proc = subprocess.run([leg, '--leg', *ids, '.75'], input='\n'.join(commands),
                              text=True, capture_output=True, timeout=5)
        rows = list(map(json.loads, proc.stdout.splitlines()))
        assert len(rows) == len(commands)
        assert proc.returncode == 0, next((r for r in rows if r['state'] == 'fault'), proc.stderr)
        assert rows[-1]['state'] == 'confirmed'
        assert rows[-1]['distance_m'] == pytest.approx(.75)
        assert sum(r['linear_cm_s'] == 3 for r in rows) == 500
        assert sum(r['angular_centirad_s'] == 10 for r in rows) == (1256 if returning else 0)
        assert all(not (r['linear_cm_s'] or r['angular_centirad_s']) for r in rows[-6:])
