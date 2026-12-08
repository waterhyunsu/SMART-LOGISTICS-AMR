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
