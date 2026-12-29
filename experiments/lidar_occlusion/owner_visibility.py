"""Stationary LDS-02 views from the #69 inspection channel. No motor endpoint."""
import argparse
import json
import time

from experiments.classroom_prep.real_field.peer_nav import Timing
from experiments.command_watchdog.continuous.live.inspect_feed import Audit, inspect

from .reobserve import report
from .stationary_visibility import report as visibility
from .swept_shadow import report as sweep


# Union of missing directions from the seven December 29 stationary captures.
# Keep these even when directly sampled once, and add new missing directions.
WATCH_DEG = (-62, -57, -56, -55, -49, 128)


class StationaryViews(Audit):
    """Only used after the owner has verified a stationary session.

    Sensor work during inspection stays bounded. Compute the full geometry
    only after the child exits successfully and has closed its serial port.
    """
    def __init__(self):
        super().__init__()
        self.now = time.time_ns
        self.timing = {topic: Timing() for topic in ('/scan', '/odom')}

    def sample(self, topic, msg, gid, seq):
        if topic in self.timing:
            stamp = msg.header.stamp
            self.timing[topic].add(stamp.sec*10**9+stamp.nanosec, self.now())
        if topic == '/joint_states' and (len(msg.velocity) != 2 or any(msg.velocity)):
            raise ValueError('expected two stationary wheels')
        if topic == '/odom' and (msg.header.frame_id != 'odom' or
                                 msg.child_frame_id != 'base_footprint'):
            raise ValueError('unexpected odometry frame')
        super().sample(topic, msg, gid, seq)

    def summary(self):
        data = super().summary()
        timing = {k: v.report() for k, v in self.timing.items()}
        if not all(t['time_ready'] for t in timing.values()):
            raise ValueError(f'local sensor timing failed: {timing}')
        scans = [dict(stamp_ns=m.header.stamp.sec*10**9 + m.header.stamp.nanosec,
                      frame_id=m.header.frame_id, angle_min=m.angle_min,
                      angle_increment=m.angle_increment, range_min=m.range_min,
                      range_max=m.range_max, ranges=m.ranges) for m in self.scans]
        split = len(scans)//2
        windows = (scans[:split], scans[split:])
        seen = [visibility(w) for w in windows]
        targets = sorted(set(WATCH_DEG).union(*(r['no_direct_deg'] for r in seen)))
        angles = None
        for rows in windows:
            for depth in (.40, .75):
                result = report(dict(scans=rows), distance_m=depth, offset_m=(-.064, 0.),
                                position_error_m=.02, yaw_error_deg=.5, max_yaw_deg=30,
                                bearings_deg=targets)
                candidates = result['common_candidates_deg']
                angles = candidates if angles is None else [a for a in angles if a in candidates]
        raw = sum(r['raw_near'] for r in seen)
        envelope = sweep(dict(scans=scans, timing=timing, source='INSPECTION_FEED'))
        if raw != sum(self.near.values()) or raw != envelope['raw_near']:
            raise ValueError('near evidence mismatch')
        return dict(**data, source='INSPECTION_FEED', local_timing_ready=True,
                    local_timing=timing, targets_deg=targets,
                    window_frames=[len(w) for w in windows],
                    no_direct_deg=[r['no_direct_deg'] for r in seen],
                    raw_near=raw, straight_sweep=envelope, common_yaw_deg=angles[0] if angles else None,
                    common_candidates_deg=angles, behind='unknown',
                    braking_verified=False, motion_authorized=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', help='field_owner or field_owner_pty for inspection only')
    parser.add_argument('--peer-gids', nargs=2, metavar=('VELOCITY', 'STATUS'),
                        help='pin the two inactive Nav2 publishers during inspection')
    args = parser.parse_args()
    data = inspect(args.binary, *(args.peer_gids or ()), audit=StationaryViews())
    print(json.dumps(data, allow_nan=False))


if __name__ == '__main__':
    main()
