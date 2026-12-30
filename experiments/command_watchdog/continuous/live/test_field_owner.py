"""End-to-end local owner with a PTY board and private velocity/status topics."""
from dataclasses import replace
import math
import os
import signal
from pathlib import Path
import struct
import subprocess
import threading
import time

import pytest

from experiments.command_watchdog.mock_opencr import MockOpenCR

BINARY = os.environ.get('MOVEIT_FIELD_OWNER_PTY')
pytestmark = pytest.mark.skipif(not BINARY, reason='requires separate field_owner_pty target')


def board_report(board, phase=0, event=0):
    """Inject only board telemetry. The separate C++ probe runs the Waffle guard."""
    struct.pack_into('<II', board._memory, 112, 0x4d570200 + phase, event)


@pytest.mark.parametrize('mode,reason', [
    ('--virtual-supervised', 'post profile requires inspection mode'),
    ('--inspect', 'missing base_scan_mm_v1'),
])
def test_profile_rejected_before_startup(tmp_path, mode, reason):
    assert Path(BINARY).name == 'field_owner_pty'
    profile = tmp_path/'invalid'
    profile.write_text('invalid')
    result = subprocess.run([BINARY, mode], capture_output=True, text=True, timeout=3,
                            env=dict(os.environ, MOVEIT_INSPECT_PROFILE=str(profile)))
    assert result.returncode == 4 and reason in result.stderr


@pytest.mark.parametrize('case', [
    'post', 'post_near', 'post_shadow', 'release', 'no_grant', 'no_board_grant',
    'host_loss', 'near', 'legacy', 'v1', 'inhibited', 'unpowered', 'frozen_board', 'late_wakeup',
    'inspect_profile',
])
def test_supervised_leg(case, tmp_path):
    filtered = case.startswith('post')
    relay = None
    grant = case != 'no_grant'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import LaserScan, BatteryState
    from experiments.classroom_prep.real_field.test_device_watchdog import Session, GOAL, PLAN
    from experiments.classroom_prep.real_field.field_sensors import sensor_value
    from experiments.imu_drift.ros_node import connect

    assert os.path.basename(BINARY) == 'field_owner_pty'
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert os.environ.get('ROS_DOMAIN_ID') == '93'
    assert not any(os.getenv(k) for k in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER'))
    rclpy.init(args=[])
    try:
        node = rclpy.create_node('collision_monitor')
        time.sleep(.6)
        assert node.get_node_names() == ['collision_monitor']
        nav = rclpy.create_node('bt_navigator')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(nav)
        connect(node)
        batteries = []
        node.create_subscription(BatteryState, '/battery_state', batteries.append, 5)
        topic = '/moveit/scan_raw' if filtered else '/scan'
        laser = node.create_publisher(LaserScan, topic, 5)
        if filtered:
            from experiments.classroom_prep.real_field.post_clearance import PostClearance
            from experiments.classroom_prep.real_field.test_navigation import initial_observation
            from experiments.imu_drift.yaw import stamp_ns
            from experiments.lidar_occlusion.motion_fusion import Pose

            body, views = [], []
            node.create_subscription(LaserScan, '/scan', body.append, 5)
            node.create_subscription(LaserScan, '/moveit/visibility_scan', views.append, 5)
        if filtered:
            profile = tmp_path/'sim.txt'
            # Side shadows outside this synthetic straight sweep, or crossing it.
            index = 75 if case == 'post' else 45
            profile.write_text(
                'base_scan_mm_v1 -75 75 -180 180 '
                '45 168 9 1 45 -168 9 1 -45 168 9 1 -45 -168 9 1'
                if case == 'post' else
                'base_scan_mm_v1 -180 180 -180 180 '
                '120 120 9 1 120 -120 9 1 -120 120 9 1 -120 -120 9 1')
            relay = subprocess.Popen([Path(BINARY).with_name('post_scan'), profile,
                                      '--ros-args', '-r', '/moveit/body_scan:=/scan'])
            limit = time.monotonic()+3
            while not laser.get_subscription_count():
                assert relay.poll() is None and time.monotonic() < limit
                time.sleep(.02)
        scan = LaserScan()
        scan.header.frame_id = 'base_scan'
        scan.angle_increment = math.tau/360
        scan.angle_max = 359 * scan.angle_increment
        scan.range_min, scan.range_max = .16, 6.
        scan.ranges = [2.] * 360

        def send_scan():
            scan.header.stamp = node.get_clock().now().to_msg()
            laser.publish(scan)

        if case == 'near':
            scan.ranges[57] = .164
        if case == 'inspect_profile':
            scan.ranges[45] = .161   # Matches the synthetic support.
            scan.ranges[44] = .25    # External return in the same shadow.
            scan.ranges[315] = math.nan  # Already missing, not a newly masked ray.
        if filtered:
            scan.ranges[index] = .165 if case == 'post' else .161
            scan.ranges[index-1] = .25 if case == 'post_near' else .75
        node.create_timer(.10, send_scan)
        cmd = node.create_publisher(TwistStamped, '/mock_owner_velocity', 5)
        status = nav.create_publisher(GoalStatusArray, '/mock_owner_status',
                                      QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        spinner = threading.Thread(target=executor.spin)
        spinner.start()
        session = Session()
        port = session.port
        try:
            virtual = MockOpenCR(waffle_geometry=True, model_heartbeat=True)
            blocked = case in ('legacy', 'v1', 'inhibited', 'unpowered')
            if case == 'unpowered':
                virtual.set_mock_torque(False)
            if case != 'legacy':
                board_report(virtual, 4 if blocked else 0)
            if case == 'v1':
                struct.pack_into('<II', virtual._memory, 112, 0x4d570100, 0)
            if case in ('frozen_board', 'late_wakeup'):
                blocked = True
            if case == 'frozen_board':
                virtual.freeze_clock = True
                struct.pack_into('<I', virtual._memory, 10, 1234)
            if case == 'inspect_profile':
                profile = tmp_path/'synthetic'
                profile.write_text('base_scan_mm_v1 -180 180 -180 180 '
                                   '120 120 9 1 120 -120 9 1 -120 120 9 1 -120 -120 9 1')
                with virtual as board:
                    result = subprocess.run(
                        [BINARY, '--inspect'], capture_output=True, text=True, timeout=35,
                        env=dict(os.environ, MOVEIT_FIELD_PTY=board.port,
                                 MOVEIT_INSPECT_PROFILE=str(profile)))
                    assert result.returncode == 0, result.stderr
                    assert not board.heartbeats and not board.commands
                lines = result.stdout.splitlines()
                raw, = [line for line in lines if line.startswith('streams=')]
                assert 'blocked=1 authorized=false' in raw
                n = int(dict(item.split('=') for item in raw.split())['scans'])
                assert n > 0
                assert (f'profile_matches=0 profile_remaining={2*n} profile_masked_rays={27*n} '
                        'profile_unscored_scans=0 authorized=false') in lines
                return
            with virtual as board, subprocess.Popen(
                    [BINARY, '--virtual-supervised'], stdin=session.c, stdout=session.p,
                    stderr=subprocess.PIPE if blocked else None,
                    env=dict(os.environ, MOVEIT_FIELD_PTY=board.port)) as child:
                session.c.close()
                session.p.close()
                try:
                    if case == 'late_wakeup':
                        # Pause only the PTY child between reads. The mock board
                        # must see no extra read, heartbeat or command on resume.
                        deadline = time.monotonic()+4
                        while len(batteries) < 5 and time.monotonic() < deadline:
                            time.sleep(.001)
                        assert len(batteries) >= 5
                        child.send_signal(signal.SIGSTOP)
                        try:
                            time.sleep(.03)
                            count = len(board.wheels)
                            time.sleep(.12)
                        finally:
                            child.send_signal(signal.SIGCONT)
                    if blocked:
                        _, error = child.communicate(timeout=6)
                        reason = (b'independent stop input unavailable' if case not in ('legacy', 'v1')
                                  else b'missing board lock report')
                        if case == 'late_wakeup':
                            reason = b'board interval: host_gap'
                            assert b' sdk_us=-1 ' in error and len(board.wheels) == count, error
                        if case == 'frozen_board':
                            reason = b'board interval: board_repeat'
                            assert b'board_delta_ms=0' in error and b'sdk_us=' in error, error
                        assert child.returncode == 4 and reason in error, error
                        if case == 'unpowered':
                            assert b'torque off' in error and b'authorized=false' in error
                        assert not board.heartbeats and not board.commands
                        return
                    # The PTY process and DDS readers start asynchronously. Keep the
                    # calibration window, then require real input rather than treating
                    # a fixed sleep as proof that discovery and pairing have finished.
                    deadline = time.monotonic() + 6.
                    time.sleep(3.3)
                    while child.poll() is None:
                        if len(batteries) >= 4:
                            if not filtered:
                                break
                            stamps = {stamp_ns(m) for m in body[-3:]}
                            if any(stamp_ns(v) in stamps and
                                   0 <= time.time_ns() - stamp_ns(v) < 180_000_000
                                   for v in views[-3:]):
                                break
                        assert time.monotonic() < deadline, 'missing PTY battery or scan pair'
                        time.sleep(.005)
                    assert child.poll() is None and len(batteries) >= 4
                    assert sensor_value('/battery_state', batteries[-1]) == pytest.approx(12.2)
                    info, = node.get_publishers_info_by_topic('/mock_owner_status')
                    session.binding = replace(session.binding, status_gid=bytes(info.endpoint_gid),
                                              leg=replace(session.binding.leg, started=time.monotonic()))
                    observed = {}
                    def receive(topic, msg, gid, seq):
                        endpoint, = node.get_publishers_info_by_topic(topic)
                        assert bytes(endpoint.endpoint_gid) == gid
                        if topic in observed:
                            assert observed[topic] + 1 == seq
                        observed[topic] = seq
                        sensor_value(topic, msg)
                        if filtered and topic == '/scan':
                            assert math.isnan(msg.ranges[index]) and msg.ranges[index-1] == .75

                    def drain():
                        while port.receive_sensor(receive):
                            pass

                    if filtered:
                        assert relay.poll() is None
                    if case in ('post', 'post_shadow'):
                        paired = {stamp_ns(m): m for m in body}
                        view = next(v for v in reversed(views) if stamp_ns(v) in paired)
                        t = stamp_ns(view)
                        msg = paired[t]
                        assert math.isnan(view.ranges[index-1]) and msg.ranges[index-1] == .75
                        assert sensor_value('/scan', msg) == 0
                        offset = -.1 if case == 'post' else 0.
                        guard = PostClearance(offset_m=(offset, 0.), radius_m=.26)
                        guard.add(msg, view, [Pose(t/1e9, 0., 0., 0.)],
                                  now_ns=time.time_ns())
                        obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
                        limited = guard.restrict(obs, scan_ns=t, now_ns=time.time_ns())
                        assert limited.raw_near_hits == 0
                        assert limited.clearance == (case == 'post')
                        if case == 'post_shadow':
                            assert not session.observe(goal=None, clearance=limited.clearance)
                            assert not board.heartbeats and not board.commands
                            return
                    if case in ('near', 'post_near'):
                        assert session.observe(goal=None)
                        assert not port.bind(session.binding)
                        assert child.wait(timeout=2) != 0
                        assert not board.heartbeats and not board.commands
                        return
                    deadline = time.monotonic() + 1.
                    while len(observed) < 5:
                        assert time.monotonic() < deadline
                        drain()
                        time.sleep(.004)
                    assert session.observe(goal=None, clearance=limited.clearance if filtered else True)
                    assert port.output()[1] == (0., 0.)
                    assert port.bind(session.binding)
                    assert port.preflight(session.beat(1))
                    state = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
                    state.goal_info.goal_id.uuid = list(bytes.fromhex(GOAL))
                    state.goal_info.stamp = nav.get_clock().now().to_msg()
                    status.publish(GoalStatusArray(status_list=[state]))
                    for seq in range(2, 7):
                        time.sleep(.032)
                        drain()
                        assert session.observe()
                        assert port.preflight(session.beat(seq)), seq
                    assert not board.commands and not board.heartbeats
                    assert cmd.get_subscription_count() == 1
                    independent = case not in ('no_grant', 'no_board_grant')
                    first_motion = 78 if independent else 72
                    for seq in range(7, 80):
                        time.sleep(.030)
                        drain()
                        assert session.observe()
                        if grant and seq == 70:
                            assert port.approve_motor(GOAL, PLAN)
                        if independent and seq == 77:
                            # The first heartbeat is consumed while disconnected.
                            # Only the zero following the second pulse qualifies.
                            assert len(board.heartbeats) == 7
                            zeros = [t for t, x, w in board.commands
                                     if t > board.heartbeats[1] and not (x or w)]
                            assert sum(t > zeros[0] and not (l or r)
                                       for t, l, r in board.wheels) >= 4
                            board_report(board, 1, 42)
                        elif independent and seq == 78:
                            assert board.commands[-1][1:] == (0, 0)
                            board_report(board, 2, 42)
                        elif independent and seq == 79:
                            assert board.commands[-1][1:] == (3, 0)
                            board_report(board, 3, 42)
                        v = TwistStamped()
                        v.header.frame_id = 'base_link'
                        v.header.stamp = node.get_clock().now().to_msg()
                        v.twist.linear.x = .03 if seq >= first_motion else 0.
                        cmd.publish(v)
                        time.sleep(.003)
                        report = port.exchange(session.beat(seq))
                        if not grant or seq < 70:
                            assert not board.heartbeats
                        if not independent and (not report or child.poll() is not None):
                            assert seq == first_motion
                            assert child.wait(timeout=2) != 0
                            assert board.commands and not any(x or w for _, x, w in board.commands)
                            return
                        assert report, seq
                    assert grant and any(x == 3 for _, x, _ in board.commands)
                    assert port.output()[1] == (.03, 0.)
                    if case == 'host_loss':
                        # This subprocess can access only a pseudo-terminal.
                        child.kill()
                        child.wait(timeout=2)
                        count = len(board.commands)
                        last_beat = board.heartbeats[-1]
                        assert board.commands[-1][1:] == (3, 0)
                        time.sleep(.65)
                        assert len(board.commands) == count
                        assert len(board.firmware_stops) == 1 and board._velocity == (0, 0)
                        assert .49 < board.firmware_stops[0] - last_beat < .65
                        return
                    port.revoke(GOAL)
                    last = len(board.heartbeats)
                    board_report(board, 5)  # No goal readback yet
                    for seq in range(80, 149):
                        if seq == 82:
                            board_report(board)
                        time.sleep(.03)
                        drain()
                        assert session.observe(goal=None)
                        report = port.stopped(session.binding, seq)
                        assert report, seq
                        if seq < 82:
                            assert report.state == 'pending'
                    assert port.output()[1] == (0., 0.)
                    assert last == len(board.heartbeats) and board.firmware_stops
                    assert report.state == 'confirmed' and port.release(session.binding)
                    assert child.wait(timeout=2) == 0
                    assert board.commands[-1][1:] == (0, 0)
                finally:
                    port.close()
                    if child.poll() is None:
                        child.terminate()
        finally:
            session.c.close()
            session.p.close()
            port.close()
            executor.shutdown()
            spinner.join(timeout=2)
            node.destroy_node()
            nav.destroy_node()
    finally:
        if relay is not None:
            relay.terminate()
            relay.wait(timeout=3)
        rclpy.shutdown()
