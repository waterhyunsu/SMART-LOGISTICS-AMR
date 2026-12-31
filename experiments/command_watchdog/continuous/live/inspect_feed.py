"""No control channel. Audit one stationary owner's DDS packets and near returns."""
from collections import Counter, defaultdict
import math
from pathlib import Path
import select
import socket
import subprocess
import sys
import re

from experiments.lidar_occlusion.recurring import post_offset_mm_1228, NEAR_M
from .sensor_feed import types, receive


class Audit:
    def __init__(self):
        self.gids = {}
        self.seq = {}
        self.count = Counter()
        self.partial = defaultdict(set)
        self.near = Counter()
        self.other = Counter()
        self.scans = []

    def sample(self, topic, msg, gid, seq):
        if (self.gids.setdefault(topic, gid) != gid or
                (topic in self.seq and seq != self.seq[topic]+1)):
            raise ValueError(f'{topic} publisher or sequence changed')
        self.seq[topic] = seq
        self.count[topic] += 1
        if topic == '/battery_state' and (not msg.present or msg.header.frame_id
                                         or not 11.2 <= msg.voltage <= 13.):
            raise ValueError('battery mismatch')
        if topic != '/scan':
            t = msg.header.stamp
            self.partial[t.sec, t.nanosec].add(topic)
            return
        self.scans.append(msg)
        for i, r in enumerate(msg.ranges):
            if 0 < r <= NEAR_M:
                bearing = math.degrees(math.remainder(
                    msg.angle_min + i * msg.angle_increment, math.tau))
                angle = round(bearing)
                mm = round(r*1000)
                error = post_offset_mm_1228(angle, mm)
                # Same diagnostic window as the #69 owner and parked AMCL.
                if -57.5 <= bearing <= -51.5 and .150 <= r < .160:
                    error = 0
                if error == 0:
                    self.near['in_band'] += 1
                elif error == 1:
                    self.near['boundary'] += 1
                else:
                    self.near['unknown'] += 1
                    self.other[angle, mm] += 1

    def summary(self):
        groups = sum(len(topics) == 4 for topics in self.partial.values())
        if not groups or len(set(self.gids.values())) != 5:
            raise ValueError('incomplete sensor stream')
        return dict(samples=dict(self.count), groups=groups, near=dict(self.near),
                    residuals=sorted(self.other.items()), authorized=False)


def prepare_codecs():
    # The initial ROS type support imports can exceed the freshness budget on
    # the Pi. Load and check the local codecs before opening the inspector.
    from rclpy.serialization import deserialize_message, serialize_message
    kinds = types()
    for kind in kinds.values():
        deserialize_message(serialize_message(kind()), kind)
    return kinds


def inspect(binary, *peers, audit=None):
    if audit is None:
        audit = Audit()
    capture(binary, *peers, audit=audit)
    return summarize(audit, bool(peers))


def capture(binary, *peers, audit):
    kinds = prepare_codecs()
    if Path(binary).name not in ('field_owner', 'field_owner_pty'):
        raise ValueError('unexpected inspector')
    args = [binary, '--inspect-feed']
    if peers:
        if (len(peers) != 2 or peers[0] == peers[1]
                or any(not re.fullmatch('[0-9a-f]{32}', p) or not int(p,16) for p in peers)):
            raise ValueError('expected two distinct Nav2 GIDs')
        args = [binary, '--inspect-peer', *peers]
    rx, tx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with rx, tx, subprocess.Popen(args, stdin=subprocess.DEVNULL,
                                  stdout=tx) as child:
        tx.close()
        try:
            while select.select([rx], [], [], 5 if audit.count else 12)[0]:
                if not rx.recv(1, socket.MSG_PEEK):
                    break
                receive(rx, kinds, audit.sample)
            else:
                raise TimeoutError('no sensor packets')
            if child.wait(timeout=3) != 0:
                raise RuntimeError('stationary inspection failed')
        finally:
            if child.poll() is None:
                child.terminate()  # --inspect-feed has no motion or control interface


def summarize(audit, paired):
    result = audit.summary()
    if paired:
        # Process the saved scans only after the sensor children have stopped.
        from experiments.lidar_occlusion.stationary_posts import report
        result['visibility'] = report(audit.scans)
    return result


if __name__ == '__main__':
    print(inspect(*sys.argv[1:]))
