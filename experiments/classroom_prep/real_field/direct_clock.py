"""Serialized field clock exchange. No clock adjustment or motion authority."""
import argparse
from contextlib import contextmanager
import os
import secrets
import time

from .field_replay import CLOCK_STEP_NS, DEADLINE_NS, _timestamp
from .peer_clock import _echo_request
from .peer_nav import check_env, pins


QUERY = '/moveit_clock/query'
REPLY = '/moveit_clock/echo'
ECHO = {REPLY: ('moveit_clock_echo', 'std_msgs/msg/UInt64MultiArray')}


@contextmanager
def direct_clock(node, runtime, echo_gid):
    """Call tick() on every owner spin. False means no completed exchange yet.

    The owner independently pins the sole PC echo writer on its trusted static
    peer route. Jazzy callbacks without publisher_gid still require a matching
    graph endpoint and the exact one-use challenge. Neither authenticates DDS.
    """
    from std_msgs.msg import UInt64MultiArray as Msg

    if type(echo_gid) is not bytes or len(echo_gid) != 16 or not any(echo_gid):
        raise ValueError('expected pinned PC echo GID')
    session = secrets.randbits(60) + 1
    start = time.monotonic_ns()
    pending = accepted = peer = None
    failed = False

    def connected():
        if failed or node.count_publishers('/clock'):
            raise ValueError('clock held or simulated')
        waiting = pending is None and accepted is None
        writer = pins(node, ECHO, wait=waiting)
        counts = (pub.get_subscription_count(), sub.get_publisher_count(),
                  node.count_publishers(QUERY))
        if writer not in (None, (echo_gid.hex(),)) or max(counts) > 1:
            raise ValueError('unexpected clock peer')
        if writer is None or min(counts) != 1:
            if not waiting:
                raise ValueError('lost clock peer')
            return False
        return True

    def receive(msg, info):
        nonlocal pending, accepted, peer, failed
        try:
            if not connected() or pending is None or type(msg) is not Msg:
                raise ValueError('unsolicited clock echo')
            gid = (info.get('publisher_gid') if isinstance(info, dict)
                   else getattr(info, 'publisher_gid', None))
            if gid is not None and bytes(gid) != echo_gid:
                raise ValueError('changed clock writer')
            data = tuple(msg.data)
            if len(data) != 8 or data[:4] != (
                    session, pending.seq, pending.wall_ns, pending.steady_ns):
                raise ValueError('unmatched clock echo')
            t2, m2, t3, m3 = data[4:]
            if (not all(map(_timestamp, data[4:])) or m3 < m2
                    or abs((t3-t2) - (m3-m2)) >= CLOCK_STEP_NS
                    or (peer and (m2 <= peer[1] or t2 <= peer[0]
                                  or abs((t2-peer[0]) - (m2-peer[1])) >= CLOCK_STEP_NS))):
                raise ValueError('invalid PC clock samples')
            runtime.end_probe(pending, t2, t3)
            accepted, pending, peer = pending.steady_ns, None, (t3, m3)
        except Exception:
            failed = True
            runtime.owner.halt()
            raise

    def tick():
        nonlocal pending, failed
        try:
            linked = connected()
            now = time.monotonic_ns()
            if pending is None and accepted is None:
                if now - start >= 10_000_000_000:
                    raise TimeoutError('clock echo discovery expired')
                if not linked:
                    return False
            else:
                oldest = accepted if accepted is not None else pending.steady_ns
                if not 0 <= now - oldest < DEADLINE_NS:
                    raise TimeoutError('clock echo expired')
            if pending is None and (accepted is None or now - accepted >= 50_000_000):
                pending = runtime.begin_probe()
                pub.publish(Msg(data=[session, pending.seq, pending.wall_ns, pending.steady_ns]))
            return accepted is not None
        except Exception:
            failed = True
            runtime.owner.halt()
            raise

    pub = node.create_publisher(Msg, QUERY, 20)
    try:
        sub = node.create_subscription(Msg, REPLY, receive, 20)
        try:
            yield tick
        finally:
            failed = True
            node.destroy_subscription(sub)
    finally:
        node.destroy_publisher(pub)


def main():
    """PC echo for a live field domain. Keep peer_clock's isolated diagnostic intact."""
    from std_msgs.msg import UInt64MultiArray as Msg
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['echo'])
    parser.parse_args()
    check_env(os.environ)
    rclpy.init(args=[])
    try:
        node = rclpy.create_node('moveit_clock_echo', start_parameter_services=False,
                                 enable_rosout=False)
        try:
            pub = node.create_publisher(Msg, REPLY, 20)

            def receive(msg, info):
                wall, steady = time.time_ns(), time.monotonic_ns()
                if (len(msg.data) != 4 or node.count_publishers('/clock')
                        or node.count_publishers(QUERY) != 1 or node.count_publishers(REPLY) != 1):
                    raise ValueError('invalid field clock query or route')
                _echo_request(tuple(msg.data), wall, steady, info, pub.publish, Msg)

            node.create_subscription(Msg, QUERY, receive, 20)
            rclpy.spin(node)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
