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


ONBOARD_REPLY = '/moveit_clock/onboard/echo'
ONBOARD_ECHO = {ONBOARD_REPLY: ('moveit_onboard_echo', 'std_msgs/msg/UInt64MultiArray')}


WIFI_QUERY = '/moveit_clock/wifi/query'
WIFI_REPLY = '/moveit_clock/wifi/echo'
WIFI_ECHO = {WIFI_REPLY: ECHO[REPLY]}
RETRY_NS = 25_000_000
MAX_RETRIES = 2


def _route(wifi, *, onboard=False):
    if type(wifi) is not bool:
        raise ValueError('expected explicit wifi clock selection')
    if type(onboard) is not bool or (onboard and wifi):
        raise ValueError('choose one clock transport')
    if onboard:
        from .onboard_nav import check_env as check_local
        check_local(os.environ)
        return '/moveit_clock/onboard/query', ONBOARD_REPLY, ONBOARD_ECHO, 20
    if not wifi:
        return QUERY, REPLY, ECHO, 20
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
    return WIFI_QUERY, WIFI_REPLY, WIFI_ECHO, qos


def check_onboard_echo(node, echo_gid):
    expected = _route(False, onboard=True)[2]
    if (type(echo_gid) is not bytes or len(echo_gid) != 16 or not any(echo_gid)
            or node.count_publishers('/clock') or pins(node, expected) != (echo_gid.hex(),)):
        raise ValueError('missing or changed onboard clock echo')


class WifiEcho:
    """One session per leg. Reuse only the original PC timestamps on retry."""

    def __init__(self):
        self.last = None
        self.copies = 0

    def reply(self, data, wall, steady):
        from std_msgs.msg import UInt64MultiArray as Msg
        if len(data) != 4 or not all(map(_timestamp, data)):
            raise ValueError('invalid clock query')
        if self.last:
            if data == self.last[:4]:
                if (self.copies >= MAX_RETRIES
                        or wall < self.last[6] or steady < self.last[7]
                        or not 0 <= steady-self.last[5] < DEADLINE_NS
                        or abs((wall-self.last[4]) - (steady-self.last[5])) >= CLOCK_STEP_NS):
                    raise ValueError('expired or excessive clock retry')
                self.copies += 1
                return Msg(data=self.last)
            if (data[0] != self.last[0] or data[1] != self.last[1]+1
                    or data[2] <= self.last[2] or data[3] <= self.last[3]):
                raise ValueError('clock query session or sequence changed')
        self.copies = 0
        self.last = (*data, wall, steady, time.time_ns(), time.monotonic_ns())
        return Msg(data=self.last)


@contextmanager
def direct_clock(node, runtime, echo_gid, *, wifi=False, onboard=False):
    """Call tick() on every owner spin. False means no completed exchange yet.

    The owner independently pins the sole PC echo writer on its trusted static
    peer route. Jazzy callbacks without publisher_gid still require a matching
    graph endpoint and the exact one-use challenge. Neither authenticates DDS.
    """
    from std_msgs.msg import UInt64MultiArray as Msg

    if type(echo_gid) is not bytes or len(echo_gid) != 16 or not any(echo_gid):
        raise ValueError('expected pinned PC echo GID')
    query, reply, expected, qos = _route(wifi, onboard=onboard)
    sent_at = retries = copies = 0
    last_reply = None
    session = secrets.randbits(60) + 1
    start = time.monotonic_ns()
    pending = accepted = peer = None
    failed = False

    def connected():
        if failed or node.count_publishers('/clock'):
            raise ValueError('clock held or simulated')
        waiting = pending is None and accepted is None
        writer = pins(node, expected, wait=waiting)
        counts = (pub.get_subscription_count(), sub.get_publisher_count(),
                  node.count_publishers(query))
        if writer not in (None, (echo_gid.hex(),)) or max(counts) > 1:
            raise ValueError('unexpected clock peer')
        if writer is None or min(counts) != 1:
            if not waiting:
                raise ValueError('lost clock peer')
            return False
        return True

    def check_age(now):
        oldest = accepted if accepted is not None else pending.steady_ns
        if not 0 <= now - oldest < DEADLINE_NS:
            raise TimeoutError('clock echo expired')

    def receive(msg, info):
        nonlocal pending, accepted, peer, failed, copies, last_reply
        try:
            if not connected() or type(msg) is not Msg:
                raise ValueError('unsolicited clock echo')
            gid = (info.get('publisher_gid') if isinstance(info, dict)
                   else getattr(info, 'publisher_gid', None))
            if gid is not None and bytes(gid) != echo_gid:
                raise ValueError('changed clock writer')
            data = tuple(msg.data)
            if wifi and copies and data == last_reply:
                check_age(time.monotonic_ns())
                copies -= 1
                return  # No new observation, no change to the pending request or TTL.
            if pending is None:
                raise ValueError('unsolicited clock echo')
            check_age(time.monotonic_ns())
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
            if wifi:
                last_reply, copies = data, retries
            accepted, pending, peer = pending.steady_ns, None, (t3, m3)
        except Exception:
            failed = True
            runtime.owner.halt()
            raise

    def tick():
        nonlocal pending, failed, sent_at, retries
        try:
            linked = connected()
            now = time.monotonic_ns()
            if pending is None and accepted is None:
                if now - start >= 10_000_000_000:
                    raise TimeoutError('clock echo discovery expired')
                if not linked:
                    return False
            else:
                check_age(now)
            if pending is None and (accepted is None or now - accepted >= 50_000_000):
                pending = runtime.begin_probe()
                retries, sent_at = 0, pending.steady_ns
            elif wifi and pending is not None and retries < MAX_RETRIES and now-sent_at >= RETRY_NS:
                retries += 1
                sent_at = now
            else:
                return accepted is not None
            pub.publish(Msg(data=[session, pending.seq, pending.wall_ns, pending.steady_ns]))
            return accepted is not None
        except Exception:
            failed = True
            runtime.owner.halt()
            raise

    pub = node.create_publisher(Msg, query, qos)
    try:
        sub = node.create_subscription(Msg, reply, receive, qos)
        try:
            yield tick
        finally:
            failed = True
            node.destroy_subscription(sub)
    finally:
        node.destroy_publisher(pub)


def main():
    """Dedicated echo process for a live field domain. Keep peer_clock's isolated diagnostic intact."""
    from std_msgs.msg import UInt64MultiArray as Msg
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['echo'])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--onboard', action='store_true', help='local Nav2 graph only')
    mode.add_argument('--wifi', action='store_true',
                      help='use bounded retries only on the dedicated wireless clock topics')
    args = parser.parse_args()
    query, reply, expected, qos = _route(args.wifi, onboard=args.onboard)
    cache = WifiEcho() if args.wifi else None
    if not args.onboard:
        check_env(os.environ)
    rclpy.init(args=[])
    try:
        node = rclpy.create_node(expected[reply][0], start_parameter_services=False,
                                 enable_rosout=False)
        try:
            pub = node.create_publisher(Msg, reply, qos)

            def receive(msg, info):
                wall, steady = time.time_ns(), time.monotonic_ns()
                if (len(msg.data) != 4 or node.count_publishers('/clock')
                        or node.count_publishers(query) != 1 or node.count_publishers(reply) != 1):
                    raise ValueError('invalid field clock query or route')
                if cache:
                    pub.publish(cache.reply(tuple(msg.data), wall, steady))
                else:
                    _echo_request(tuple(msg.data), wall, steady, info, pub.publish, Msg)

            node.create_subscription(Msg, query, receive, qos)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
