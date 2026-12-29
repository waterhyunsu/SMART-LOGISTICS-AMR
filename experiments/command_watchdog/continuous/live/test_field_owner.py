"""End-to-end local owner with a PTY board and private velocity/status topics."""
from dataclasses import replace
import math
import os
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


@pytest.mark.parametrize('case', [
    'release', 'no_grant', 'no_board_grant', 'host_loss', 'near', 'legacy', 'v1', 'inhibited', 'unpowered',
])
def test_supervised_leg(case):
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
        laser = node.create_publisher(LaserScan, '/scan', 5)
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
            with virtual as board, subprocess.Popen(
                    [BINARY, '--virtual-supervised'], stdin=session.c, stdout=session.p,
                    stderr=subprocess.PIPE if blocked else None,
                    env=dict(os.environ, MOVEIT_FIELD_PTY=board.port)) as child:
                session.c.close()
                session.p.close()
                try:
                    if blocked:
                        _, error = child.communicate(timeout=6)
                        reason = (b'independent stop input unavailable' if case not in ('legacy', 'v1')
                                  else b'missing board lock report')
                        assert child.returncode == 4 and reason in error
                        if case == 'unpowered':
                            assert b'torque off' in error and b'authorized=false' in error
                        assert not board.heartbeats and not board.commands
                        return
                    time.sleep(3.3)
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

                    def drain():
                        while port.receive_sensor(receive):
                            pass

                    if case == 'near':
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
                    assert session.observe(goal=None)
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
        rclpy.shutdown()
