"""Opt-in two-beam telemetry. Publisher and subscriber need synchronized clocks."""
from contextlib import ExitStack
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
    age = time_ns() - sent_ns
    if (not -100_000_000 <= age < 1_000_000_000 or len(values) != 2
            or any(v not in (-1, 0, 1) for v in values)):
        return None, None
    return tuple(None if v == -1 else bool(v) for v in values)


def subscribe(manager, topic):
    def receive(msg, info):
        stamp = info['source_timestamp']
        pair = decode(msg.data, stamp) if sub.get_publisher_count() == 1 else (None, None)
        manager.observe_slots(*pair, age=max(0, time_ns() - stamp) / 1e9)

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
