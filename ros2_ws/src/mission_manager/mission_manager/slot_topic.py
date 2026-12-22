"""Opt-in two-beam telemetry. Publisher and subscriber need synchronized clocks."""
from collections import deque
from contextlib import ExitStack
import sqlite3
from time import monotonic_ns, time_ns

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from std_msgs.msg import Int8MultiArray

from mission_manager.slot_input import BeamPair, SAMPLE_SEC, STABLE_SAMPLES, STALE_SEC

QOS = QoSProfile(depth=1, lifespan=Duration(seconds=STALE_SEC))
TOPIC = 'bag_slots'
STALE_NS = int(STALE_SEC * 1e9)


def single_source(node, topic):
    """Track the discovered publisher even when the count stays at one."""
    endpoints = node.get_publishers_info_by_topic(topic)
    if len(endpoints) != 1:
        return None
    gid = tuple(getattr(endpoints[0], 'endpoint_gid', ()))
    return gid if any(gid) else None


def decode(values, sent_ns):
    if type(sent_ns) is not int or sent_ns <= 0 or not _fresh(time_ns() - sent_ns):
        return None, None
    return _pair(values)


def _fresh(age_ns):
    return -100_000_000 <= age_ns < STALE_NS


def _pair(values):
    if len(values) != 2 or any(v not in (-1, 0, 1) for v in values):
        return None, None
    return tuple(None if v == -1 else bool(v) for v in values)


def subscribe(manager, topic):
    last_stamp = last_receipt = source = None
    recovering = False
    recent = deque(maxlen=STABLE_SAMPLES)

    def receive(msg, info):
        nonlocal last_stamp, last_receipt, source, recovering
        stamp = info.get('source_timestamp')
        now, receipt = time_ns(), monotonic_ns()
        age_ns = now - stamp if type(stamp) is int and stamp > 0 else STALE_NS
        publisher = single_source(manager, topic) if sub.get_publisher_count() == 1 else None
        pair = (None, None)
        if (publisher is None or (source is not None and publisher != source)
                or (last_receipt is not None and not 0 <= receipt - last_receipt < STALE_NS)
                or (last_stamp is not None and now - last_stamp >= STALE_NS)
                or (last_stamp is not None and type(stamp) is int and stamp - last_stamp >= STALE_NS)):
            recovering = True
            recent.clear()
        if (publisher is not None and _fresh(age_ns)
                and (last_stamp is None or stamp > last_stamp)):
            last_stamp, last_receipt, source = stamp, receipt, publisher
            pair = _pair(msg.data)
            if recovering:
                if None in pair or (recent and recent[-1][1] != pair):
                    recent.clear()
                if None not in pair:
                    recent.append((stamp, pair))
                if len(recent) == STABLE_SAMPLES and _fresh(now - recent[0][0]):
                    recovering = False
                else:
                    # Keep an unexpected change visible during travel but never
                    # allow an isolated sample to clear an alarm or arm a goal.
                    pair = tuple(None if seen == (job is not None) else seen
                                 for seen, job in zip(pair, manager.state.slot_jobs))
        else:
            recent.clear()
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
