"""Synthetic DDS + D's Nav2StopObserver + A's FieldNavigation on a test clock.

No robot, command topics or action clients. Velocity-shaped messages stay on
randomly namespaced sample_* wires. Only the optional comparison uses rclpy
subscriptions. The observer receives the original CDR and GID together.

source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/amr_navigation:$PYTHONPATH"
MOVEIT_GID_BENCH=1 python3 -m pytest -qs experiments/classroom_prep/real_field/test_gid_bench.py
"""
from contextlib import contextmanager, ExitStack
from dataclasses import replace
import os
from pathlib import Path
import secrets
import socket
import subprocess
import time
from types import SimpleNamespace

import pytest

from .bench_navigator import _isolate
from .gid_receiver import ObserverNode, PublisherError, Receiver


def endpoint(topic):
    return SimpleNamespace(node_name='fixture', node_namespace='/test',
                           topic_type=('nav_msgs/msg/Odometry' if topic == 'odom'
                                       else 'action_msgs/msg/GoalStatusArray'),
                           endpoint_gid=topic[0].encode() * 16)


@pytest.mark.parametrize('bad', ['missing', 'duplicate', 'owner', 'type', 'zero',
                                 'swap', 'unknown', 'old', 'closed', 'oversize', 'alias', 'null'])
def test_no_sample_can_inherit_a_graph_identity(bad):
    pubs = {t: [endpoint(t)] for t in ('odom', 'child_status')}
    node = SimpleNamespace(get_publishers_info_by_topic=pubs.get, get_namespace=lambda: '/test',
                           resolve_topic_name=lambda t: t)
    faults = []
    channels = {k: (topic, endpoint(topic).topic_type, pytest.fail)
                for k, topic in ((b'o', 'odom'), (b's', 'child_status'))}
    receiver = Receiver(node, channels, lambda: faults.append(True))
    packet = b'o' + receiver.owner(b'o') + b'payload'
    if bad == 'missing':
        pubs['odom'].clear()
    elif bad == 'duplicate':
        pubs['odom'].append(endpoint('odom'))
    elif bad == 'owner':
        pubs['odom'][0].node_name = 'someone_else'
    elif bad == 'type':
        pubs['odom'][0].topic_type = 'wrong'
    elif bad == 'zero':
        packet = b'o' + bytes(16) + b'payload'
    elif bad == 'swap':
        pubs['child_status'][0].endpoint_gid = b'x' * 16
    elif bad == 'unknown':
        packet = b'o' + b'x' * 16 + b'payload'
    elif bad == 'old':
        pubs['odom'][0].endpoint_gid = b'x' * 16
    elif bad == 'alias':
        pubs['child_status'][0].endpoint_gid = receiver.owner(b'o')
    elif bad == 'null':
        pubs['odom'][0].endpoint_gid = None
    elif bad == 'oversize':
        packet += bytes(8192)
    stream, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with stream, peer:
        if bad == 'closed':
            peer.close()
        else:
            peer.send(packet)
        with pytest.raises(PublisherError):
            receiver.receive(stream)
        with pytest.raises(PublisherError, match='receiver failed'):
            receiver.receive(stream)
    assert faults == [True]


@contextmanager
def capture(directory):
    # Run in a fresh process before any rclpy.init(). Override the random BENCH domain.
    import rclpy
    if rclpy.ok():
        pytest.fail('run this BENCH in a fresh process')
    source = Path(__file__).with_name('gid_capture')
    subprocess.run(['cmake', '-S', source, '-B', directory], check=True, timeout=45)
    subprocess.run(['cmake', '--build', directory], check=True, timeout=90)
    token = secrets.token_hex(12)
    stream, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with _isolate(str(directory)), stream, peer:
        os.environ['ROS_DOMAIN_ID'] = '88'
        stream.settimeout(3.)
        with ExitStack() as guard:
            rclpy.init(args=[])
            guard.callback(rclpy.try_shutdown)
            node = rclpy.create_node('fixture', namespace='/gid_bench_' + token)
            guard.callback(node.destroy_node)
            proc = subprocess.Popen([directory/'gid_capture', token, str(peer.fileno())],
                                    pass_fds=(peer.fileno(),))
            peer.close()
            try:
                yield node, stream
                assert proc.poll() is None
            finally:
                proc.terminate()
                try:
                    proc.wait(5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise


def matched(publishers, *, probe=False):
    deadline = time.monotonic() + 5
    while any(pub.get_subscription_count() != (2 if key == b'o' and probe else 1)
              for key, pub in publishers.items()):
        assert time.monotonic() < deadline, 'missing or unexpected reader'
        time.sleep(.02)
    # Sensor QoS is best effort. Allow the remote reader to finish discovery.
    time.sleep(.3)


def status(uid, code):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    entry = GoalStatus(status=code)
    entry.goal_info.goal_id.uuid = list(uid)
    return GoalStatusArray(status_list=[entry])


def velocity(speed, stamp):
    from geometry_msgs.msg import TwistStamped
    msg = TwistStamped()
    msg.header.stamp.sec = stamp
    msg.twist.linear.x = speed
    return msg


def odom(trial):
    from nav_msgs.msg import Odometry
    msg = Odometry(child_frame_id='base_footprint')
    msg.header.frame_id = 'odom'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(trial.ns(), 10**9)
    msg.pose.pose.position.x = trial.data.pose[0]
    msg.pose.pose.orientation.w = 1.
    return msg


def exercise(trial, node, stream, publishers, scenario):
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from amr_navigation.stop_observer import Nav2StopObserver
    from mission_manager.navigation_commands import NavigationError
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    adapter = ObserverNode(node)
    observer = Nav2StopObserver(adapter, decel_lin=.5, decel_ang=1., frequency=20.,
                                on_odom=trial.app.odometry, clock=lambda: trial.now)
    receiver = adapter.connect(lambda: trial.app.odometry(None, b''))
    assert observer.odom_gid() == receiver.owner(b'o')
    trial.data = replace(trial.data, odom_gid=observer.odom_gid())
    trial.nav.status_gid = receiver.owner(b'p')
    trial.tick()
    trial.start()
    observer.bind(trial.nav.goal_id)
    parent, child = bytes.fromhex(trial.nav.goal_id), secrets.token_bytes(16)

    def send(key, sample):
        publishers[key].publish(sample)
        assert receiver.receive(stream) == (key, sample, receiver.owner(key))

    def tick():
        report = observer.report(local_queue_empty=True)
        trial.tick(no_active_goal=report['no_active_goal'],
                   no_pending_dispatch=report['no_pending_dispatch'])
        return report

    send(b'p', status(parent, 2))
    send(b'0', status(child, 2))
    for key in '1234567':
        send(key.encode(), GoalStatusArray())  # No other active child.
    for key in (b'u', b's', b'f'):
        send(key, velocity(.16, 9))

    if scenario == 'replacement':
        # Native rclpy is diagnostic only. Never pair its payload with C++ metadata.
        native = []
        probe = node.create_subscription(Odometry, 'sample_o',
                                         lambda msg, info: native.append((msg, info)),
                                         qos_profile_sensor_data)
        matched(publishers, probe=True)
        for i in range(10):
            msg = odom(trial)
            msg.pose.pose.position.x = i / 100.
            send(b'o', msg)
            rclpy.spin_once(node, timeout_sec=1.)
            assert native[-1][0] == msg
        assert len(native) == 10
        ids = [info.get('publisher_gid') if isinstance(info, dict)
               else getattr(info, 'publisher_gid', None) for _, info in native]
        assert all(gid is None or bytes(gid) == receiver.owner(b'o') for gid in ids)
        print(f'native rclpy publisher_gid coverage: {sum(gid is not None for gid in ids)}/10')
        assert node.destroy_subscription(probe)
        assert node.destroy_publisher(publishers[b'o'])
        publishers[b'o'] = node.create_publisher(Odometry, 'sample_o', qos_profile_sensor_data)
        matched(publishers)
        assert observer.odom_gid() and observer.odom_gid() != receiver.owner(b'o')
        publishers[b'o'].publish(msg)
        with pytest.raises(PublisherError, match='publisher changed'):
            receiver.receive(stream)
    elif scenario == 'missing':
        # Drop just the publisher ID from a real packet at the private socket boundary.
        publishers[b'0'].publish(status(child, 4))
        raw = stream.recv(9000)
        assert raw[:17] == b'0' + receiver.owner(b'0')
        packet = raw[:1] + bytes(16) + raw[17:]
        with pytest.raises(PublisherError, match='missing sample GID'):
            receiver.receive(SimpleNamespace(recvmsg=lambda _: (packet, [], 0, None)))
    else:
        assert scenario in ('normal', 'restart')
        trial.data = replace(trial.data, pose=trial.points['S1'])
        trial.nav.state = 'succeeded'
        send(b'p', status(parent, 4))
        send(b'u', velocity(0., 10))
        tick()
        # Model a 20 Hz same-stamp ramp on D's synthetic clock.
        for speed in (.135, .110, .085, .060, .035, .010, 0.):
            trial.now += .03
            for key in (b's', b'f'):
                send(key, velocity(speed, 10))
            tick()
        for _ in range(7):
            assert not tick()['no_active_goal']  # FollowPath still active.
        send(b'0', status(child, 4))
        assert not observer.report(local_queue_empty=False)['no_pending_dispatch']
        report = tick()
        assert not report['reasons'], report
        assert report['tail_counts'] == {'smoothed': 6, 'final': 6}
        if scenario == 'normal':
            for _ in range(105):
                tick()
                send(b'o', odom(trial))
            assert trial.app.get('S1')['state'] == 'ARRIVED' and trial.driver.goal is None
            return
        send(b'f', velocity(.05, 10))
        report = tick()
        assert not report['no_pending_dispatch']
        assert any('non-zero after' in s for s in report['reasons'])

    assert trial.driver.revoked and trial.nav.canceled
    assert trial.app.get('S1')['state'] == 'REVIEW'
    with pytest.raises(NavigationError):
        trial.send('HOME')
    assert len(trial.nav.sent) == 1


@pytest.mark.skipif(os.getenv('MOVEIT_GID_BENCH') != '1', reason='opt-in local Jazzy DDS')
def test_jazzy_gid_to_python(tmp_path, monkeypatch):
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
    from .test_navigation import Trial

    root = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(root/'ros2_ws/src/amr_navigation'))
    with capture(tmp_path) as (node, stream):
        publishers = {}
        for key in ObserverNode.KEYS.values():
            if key == 'o':
                kind, qos = Odometry, qos_profile_sensor_data
            elif key in 'usf':
                kind, qos = TwistStamped, 10
            else:
                kind, qos = GoalStatusArray, qos_profile_action_status_default
            publishers[key.encode()] = node.create_publisher(kind, 'sample_' + key, qos)
        matched(publishers)
        for scenario in ('normal', 'restart', 'missing', 'replacement'):
            trial = Trial(tmp_path/(scenario + '.db'))
            try:
                exercise(trial, node, stream, publishers, scenario)
                print('D observer + A BENCH passed:', scenario)
            finally:
                trial.app.close()
