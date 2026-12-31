"""Separate ROS publisher, invalid frames, expiry, restart and recovery."""
from contextlib import contextmanager
import subprocess
import sys
from time import monotonic, time_ns
from uuid import uuid4

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from mission_manager.node import MissionManager
from mission_manager.slot_topic import decode


@pytest.mark.parametrize('values,age', [
    ([0], 0), ([0, 0, 0], 0), ([2, 0], 0), ([0, -2], 0),
    ([0, 0], 1_100_000_000), ([0, 0], -1_000_000_000),
])
def test_invalid_frames(values, age):
    assert decode(values, time_ns() - age) == (None, None)


@contextmanager
def source(topic, pair):
    code = """
import rclpy, sys
from mission_manager.slot_topic import make_publisher
rclpy.init(args=[])
node = rclpy.create_node('slot_source')
publish = make_publisher(node, sys.argv[1])
node.create_timer(.05, lambda: publish(tuple(bool(int(v)) for v in sys.argv[2])))
rclpy.spin(node)
"""
    proc = subprocess.Popen([sys.executable, '-c', code, topic, pair])
    try:
        yield
    finally:
        proc.terminate()
        proc.wait(5)


def test_disconnect_reconnect_and_wrong_slot():
    ctx = Context()
    ctx.init(args=[])
    topic = '/slots_' + uuid4().hex
    manager = MissionManager(context=ctx, parameter_overrides=[
        Parameter('bag_slot_topic', value=topic),
        Parameter('monitor_bag_slots', value=True),
        Parameter('max_payload_bags', value=2)])
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(manager)

    def wait(predicate):
        end = monotonic() + 8
        while not predicate():
            assert monotonic() < end, manager.slot_status()
            executor.spin_once(timeout_sec=.05)

    try:
        assert not manager.payload_ready()
        with source(topic, '00'):
            wait(manager.payload_ready)
            with source(topic, '00'):
                wait(lambda: manager.count_publishers(topic) == 2 and not manager.payload_ready())
            wait(manager.payload_ready)
        wait(lambda: manager.slot_status()['occupied'] == [None, None])
        assert not manager.payload_ready()
        with source(topic, '01'):
            wait(lambda: manager.state.slot_alarm)
            assert not manager.payload_ready()
        with source(topic, '00'):
            wait(manager.payload_ready)
            assert not manager.state.slot_alarm
    finally:
        executor.shutdown()
        manager.destroy_node()
        ctx.shutdown()


def attach_receiver(node, monkeypatch):
    from types import SimpleNamespace
    from mission_manager.slot_topic import subscribe

    messages = []

    def attach(kind, topic, callback, qos):
        messages.append(callback)
        return SimpleNamespace(get_publisher_count=lambda: 1)

    monkeypatch.setattr(node, 'create_subscription', attach)
    monkeypatch.setattr(node, 'get_publishers_info_by_topic',
                        lambda _: [SimpleNamespace(endpoint_gid=[1])])
    subscribe(node, 'test_bag_slots')
    receive, = messages

    def send(pair, stamp=None):
        receive(SimpleNamespace(data=pair), {'source_timestamp': stamp if stamp is not None else time_ns()})

    return send


@pytest.mark.parametrize('disruption', ['source', 'receipt', 'replacement'])
def test_reconnect_requires_new_continuous_samples(tmp_path, monkeypatch, disruption):
    from types import SimpleNamespace
    from test_bag_slots import monitored

    with monitored(tmp_path / 'db') as node:
        send = attach_receiver(node, monkeypatch)
        now = 20_000_000_000
        received = now
        monkeypatch.setattr('mission_manager.slot_topic.time_ns', lambda: now)
        monkeypatch.setattr('mission_manager.slot_topic.monotonic_ns', lambda: received)
        send([0, 0], now)
        assert node.payload_ready()
        if disruption == 'source':
            now += 1_000_000_000
        elif disruption == 'receipt':
            received += 1_000_000_000
        else:
            monkeypatch.setattr(node, 'get_publishers_info_by_topic',
                                lambda _: [SimpleNamespace(endpoint_gid=[2])])
        for i, data in enumerate(([0, 0], [0, 0], [-1, 0], [0, 0], [0, 0], [0, 0])):
            now += 50_000_000
            received += 50_000_000
            send(data, now)
            assert node.payload_ready() is (i == 5)


def test_stalled_stream_does_not_hide_new_alarm_or_allow_first_recovery(tmp_path, monkeypatch):
    from test_bag_slots import monitored

    with monitored(tmp_path / 'db') as node:
        send = attach_receiver(node, monkeypatch)
        now = 20_000_000_000
        monkeypatch.setattr('mission_manager.slot_topic.time_ns', lambda: now)
        send([0, 0], now)
        assert node.claim_next_goal()
        now += 2_000_000_000
        send([1, 0], now)
        assert node.state.slot_alarm
        for i in range(3):
            now += 50_000_000
            send([0, 0], now)
            assert node.state.slot_alarm is (i != 2)


@pytest.mark.parametrize('offset', [0, -1])
def test_older_or_repeated_source_stamp_cannot_clear_newer_fault(tmp_path, monkeypatch, offset):
    from test_bag_slots import monitored

    with monitored(tmp_path / 'db') as node:
        send = attach_receiver(node, monkeypatch)
        now = 20_000_000_000
        monkeypatch.setattr('mission_manager.slot_topic.time_ns', lambda: now)
        stamp = now - 100_000_000
        send([1, 0], stamp)
        assert node.state.slot_alarm
        send([0, 0], stamp + offset)
        assert node.state.slot_alarm and not node.payload_ready()
        send([0, 0], now)
        assert not node.state.slot_alarm and node.payload_ready()


def test_failed_alarm_clear_does_not_escape_subscription(tmp_path, monkeypatch):
    from test_bag_slots import monitored

    with monitored(tmp_path / 'db') as node:
        send = attach_receiver(node, monkeypatch)
        node.observe_slots(True, False)
        node.state.db.execute('PRAGMA query_only=ON')
        send([0, 0])
        assert node.state.slot_alarm and not node.payload_ready()
        node.state.db.execute('PRAGMA query_only=OFF')
        send([0, 0])
        assert not node.state.slot_alarm and node.payload_ready()


def test_failed_alarm_write_still_requires_restoration_after_arrival(tmp_path, monkeypatch):
    from test_bag_slots import monitored

    with monitored(tmp_path / 'db') as node:
        send = attach_receiver(node, monkeypatch)
        send([0, 0])
        step = node.claim_next_goal().step_id
        node.state.db.execute('PRAGMA query_only=ON')
        send([1, 0])
        assert not node.payload_ready()
        node.state.db.execute('PRAGMA query_only=OFF')
        assert node.arrive(step)
        send([1, 0])
        assert node.slot_status()['alarm'] and not node.slot_status()['handoff_ready']
        send([0, 0])
        send([1, 0])
        assert node.slot_status()['handoff_ready']


def test_classroom_profile_requires_beam_and_handoff_for_each_slot(monkeypatch):
    from pathlib import Path
    from types import SimpleNamespace
    from std_msgs.msg import Int8MultiArray
    from test_contract import mock_optimizer
    from test_dds import job

    profile = Path(__file__).resolve().parents[1] / 'config/classroom_demo.yaml'
    ctx = Context()
    ctx.init(args=['--ros-args', '--params-file', str(profile)])
    callbacks = {}

    def subscribe(self, kind, topic, callback, qos):
        assert kind is Int8MultiArray and topic == '/bag_slots'
        callbacks[topic] = callback
        return SimpleNamespace(get_publisher_count=lambda: 1)

    monkeypatch.setattr(MissionManager, 'create_subscription', subscribe)
    monkeypatch.setattr(MissionManager, 'get_publishers_info_by_topic',
                        lambda self, topic: [SimpleNamespace(endpoint_gid=[1])])
    node = MissionManager(context=ctx)
    try:
        assert node.get_parameter('monitor_bag_slots').value is True
        assert node.get_parameter('bag_slot_topic').value == '/bag_slots'
        assert node.max_payload_bags == 2
        state = node.state
        state.add_steps(job('a') + job('b'))
        plan = mock_optimizer(state.request('HOME', 'r'))
        plan.ordered_step_ids = ['a-p', 'b-p', 'a-d', 'b-d']
        assert state.apply(plan)

        def publish(values):
            callbacks['/bag_slots'](Int8MultiArray(data=values), {'source_timestamp': time_ns()})

        assert node.claim_next_goal() is None
        publish([0, 0])
        for step, slot, expected in [
                ('a-p', 1, [1, 0]), ('b-p', 2, [1, 1]),
                ('a-d', 1, [0, 1]), ('b-d', 2, [0, 0])]:
            assert node.claim_next_goal().step_id == step
            assert node.arrive(step)
            assert node.slot_status()['target_slot'] == slot
            publish([-1, expected[1]])
            assert node.handoff('unknown-' + step, state.mission_id, step) == 'rejected'
            publish(expected)
            assert node.slot_status()['handoff_ready']
            assert node.claim_next_goal() is None
            assert node.handoff(step, state.mission_id, step) == 'accepted'
        assert state.slot_jobs == [None, None]
    finally:
        node.destroy_node()
        ctx.shutdown()
