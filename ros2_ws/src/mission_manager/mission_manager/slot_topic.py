"""Opt-in two-beam telemetry. Publisher and subscriber need synchronized clocks."""
from contextlib import ExitStack
import sqlite3
from time import time_ns

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from std_msgs.msg import Int8MultiArray

from mission_manager.slot_input import BeamPair, SAMPLE_SEC

QOS = QoSProfile(depth=1, lifespan=Duration(seconds=1))
TOPIC = 'bag_slots'


def decode(values, sent_ns):
    if not _fresh(time_ns() - sent_ns):
        return None, None
    return _pair(values)


def _fresh(age_ns):
    return -100_000_000 <= age_ns < 1_000_000_000


def _pair(values):
    if len(values) != 2 or any(v not in (-1, 0, 1) for v in values):
        return None, None
    return tuple(None if v == -1 else bool(v) for v in values)


def subscribe(manager, topic):
    last_stamp = None

    def receive(msg, info):
        nonlocal last_stamp
        stamp = info['source_timestamp']
        age_ns = time_ns() - stamp
        pair = (None, None)
        if (sub.get_publisher_count() == 1 and _fresh(age_ns)
                and (last_stamp is None or stamp > last_stamp)):
            last_stamp = stamp
            pair = _pair(msg.data)
        try:
            manager.observe_slots(*pair, age=max(0, age_ns) / 1e9)
        except sqlite3.Error as error:
            manager.get_logger().error(f'Could not persist bag-slot alarm: {error}',
                                       throttle_duration_sec=1.0)

    sub = manager.create_subscription(Int8MultiArray, topic, receive, QOS)


def make_publisher(node, topic=TOPIC):
    pub = node.create_publisher(Int8MultiArray, topic, QOS)

    def publish(pair):
        pub.publish(Int8MultiArray(data=[-1 if v is None else int(v) for v in pair]))

    return publish


def main():
    rclpy.init()
    try:
        with ExitStack() as stack:
            node = rclpy.create_node('bag_slot_publisher')
            stack.callback(node.destroy_node)
            pair = BeamPair(stack)
            publish = make_publisher(node)
            node.create_timer(SAMPLE_SEC, lambda: publish(pair.read()))
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
