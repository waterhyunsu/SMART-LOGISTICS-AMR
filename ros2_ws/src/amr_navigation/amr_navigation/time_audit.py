"""Scan, odometry and odom->base TF timing as AMCL sees it. [초안-팀합의필요]

python3 -m amr_navigation.time_audit record --out T.csv --seconds 30   # subscribe only
python3 -m amr_navigation.time_audit summary T.csv [--v 0.03 --w 0.10]

Recording subscribes to /scan, /odom and /tf only. It publishes nothing, sends
no goal and sets no pose. Each row keeps the header stamp and the PC wall-clock
receive time in integer nanoseconds, plus the newest odom->base TF stamp held
when the row arrived.

What the summary answers:
- latency: PC receive time minus header stamp per stream. Negative = stamped in
  the PC's future (clock offset).
- scan_lead_over_tf: scan stamp minus the newest odom->base TF stamp at receipt.
  A positive value can make the filter wait. This recorder cannot tell
  whether the scan was ultimately dropped.
- tf_age_at_receipt: PC now minus the newest odom->base stamp. Jazzy AMCL looks
  up the initial pose from its stamp to ``now()``. Any positive age therefore
  suggests a possible need for extrapolation. Check the AMCL log separately.
- pose_error_estimate: illustrative displacement if the median latency gap
  came entirely from clock skew. Transport delay is not a pose error bound.
"""
import csv
import json
import statistics
import sys

FIELDS = ['kind', 'stamp_ns', 'recv_ns', 'tf_stamp_ns']


def load(path):
    rows = []
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            rows.append(dict(kind=row['kind'], stamp_ns=int(row['stamp_ns']),
                             recv_ns=int(row['recv_ns']),
                             tf_stamp_ns=int(row['tf_stamp_ns']) if row['tf_stamp_ns'] else None))
    if any(a['recv_ns'] > b['recv_ns'] for a, b in zip(rows, rows[1:])):
        raise ValueError('receive time regresses')
    return rows


def _ms(values):
    if not values:
        return None
    values = sorted(values)
    q = lambda p: values[min(len(values) - 1, int(p * (len(values) - 1) + 0.5))]
    return dict(n=len(values), min=round(values[0] / 1e6, 3), median=round(q(0.5) / 1e6, 3),
                p95=round(q(0.95) / 1e6, 3), max=round(values[-1] / 1e6, 3))


def summarize(rows, v=0.03, w=0.10, filter_tolerance=0.1, controller_tolerance=0.1):
    out = {}
    lat = {}
    for kind in ('scan', 'odom', 'tf'):
        items = [r for r in rows if r['kind'] == kind]
        lat[kind] = [r['recv_ns'] - r['stamp_ns'] for r in items]
        gaps = [b['recv_ns'] - a['recv_ns'] for a, b in zip(items, items[1:])]
        span = (items[-1]['recv_ns'] - items[0]['recv_ns']) / 1e9 if len(items) > 1 else 0
        out[kind] = dict(count=len(items), rate_hz=round((len(items) - 1) / span, 2) if span else None,
                         latency_ms=_ms(lat[kind]),
                         stamped_in_pc_future=sum(x < 0 for x in lat[kind]),
                         max_receive_gap_ms=round(max(gaps) / 1e6, 3) if gaps else None)
    scans = [r for r in rows if r['kind'] == 'scan' and r['tf_stamp_ns'] is not None]
    out['missing_streams'] = [kind for kind, delays in lat.items() if not delays]
    out['scans_without_tf'] = out['scan']['count'] - len(scans)
    out['timing_samples_complete'] = not out['missing_streams'] and not out['scans_without_tf']
    lead = [r['stamp_ns'] - r['tf_stamp_ns'] for r in scans]
    out['scan_lead_over_tf_ms'] = _ms(lead)
    out['scans_waiting_for_tf'] = sum(x > 0 for x in lead)
    out['scans_beyond_filter_tolerance'] = sum(x > filter_tolerance * 1e9 for x in lead)
    age = [r['recv_ns'] - r['tf_stamp_ns'] for r in rows if r['tf_stamp_ns'] is not None]
    out['tf_age_at_receipt_ms'] = _ms(age)
    out['tf_age_over_controller_tolerance'] = sum(x > controller_tolerance * 1e9 for x in age)
    if lat['scan'] and lat['odom']:
        skew = abs(statistics.median(lat['scan']) - statistics.median(lat['odom'])) / 1e9
        out['scan_odom_latency_difference_ms'] = round(skew * 1e3, 3)
        out['pose_error_estimate'] = dict(v_mps=v, w_radps=w, position_m=round(abs(v) * skew, 5),
                                       yaw_rad=round(abs(w) * skew, 5))
    notes = []
    if not out['timing_samples_complete']:
        notes.append('incomplete timing data: check missing streams and scans without TF')
    if any(out[k]['stamped_in_pc_future'] for k in ('scan', 'odom', 'tf')):
        notes.append('stamps in the PC future: check clocks and timestamp sources')
    if out['tf_age_at_receipt_ms'] and out['tf_age_at_receipt_ms']['min'] > 0:
        notes.append('newest odom TF is always older than PC now: the AMCL initial pose '
                     'lookup may need future extrapolation; check AMCL logs')
    if out['scans_beyond_filter_tolerance']:
        notes.append('some scans lead TF beyond the filter tolerance and can be dropped')
    out['limits'] = dict(filter_tolerance_s=filter_tolerance, controller_tolerance_s=controller_tolerance)
    out['notes'] = notes
    return out


def record(out, seconds, base='base_footprint', odom='odom'):
    import time
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node('amr_time_audit')
    rows, newest = [], [None]
    stamp = lambda h: h.stamp.sec * 1_000_000_000 + h.stamp.nanosec

    def add(kind, header):
        rows.append(dict(kind=kind, stamp_ns=stamp(header), recv_ns=time.time_ns(),
                         tf_stamp_ns=newest[0] if newest[0] is not None else ''))

    def on_tf(msg):
        for t in msg.transforms:
            if t.header.frame_id.lstrip('/') == odom and t.child_frame_id.lstrip('/') == base:
                value = stamp(t.header)
                if newest[0] is None or value > newest[0]:
                    newest[0] = value
                add('tf', t.header)

    node.create_subscription(LaserScan, 'scan', lambda m: add('scan', m.header), qos_profile_sensor_data)
    node.create_subscription(Odometry, 'odom', lambda m: add('odom', m.header), qos_profile_sensor_data)
    node.create_subscription(TFMessage, 'tf', on_tf, 100)
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        with open(out, 'x', newline='') as sink:
            writer = csv.DictWriter(sink, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        node.destroy_node()
        rclpy.try_shutdown()
    print(f'time_audit: {len(rows)} rows -> {out}', file=sys.stderr)


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description='scan/odom/TF timing audit')
    sub = parser.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('--out', required=True)
    r.add_argument('--seconds', type=float, default=30.0)
    r.add_argument('--base', default='base_footprint')
    s = sub.add_parser('summary')
    s.add_argument('csv')
    s.add_argument('--v', type=float, default=0.03)
    s.add_argument('--w', type=float, default=0.10)
    a = parser.parse_args(argv)
    if a.cmd == 'record':
        record(a.out, a.seconds, a.base)
    else:
        print(json.dumps(summarize(load(a.csv), a.v, a.w), ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
