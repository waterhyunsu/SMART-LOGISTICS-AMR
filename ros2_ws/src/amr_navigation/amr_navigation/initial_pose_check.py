"""Set the AMCL initial pose only after a measured stop, then check 5 AMCL poses.

python3 -m amr_navigation.initial_pose_check --x X --y Y --yaw YAW --out PRIVATE.json
    [--stop-s 2.0 --samples 5 --pos-tol 0.02 --yaw-tol 0.03 --cov-max 0.0025 --dry-run]

1. Subscribe /odom. Require |v| and |w| < 0.001 for ``stop-s`` seconds by header
   stamp, at least 10 samples, gaps < 180 ms. Otherwise exit without publishing.
2. Publish /initialpose once (frame map). The stamp is the newest odom stamp, not
   PC now. Jazzy AMCL still looks up to now(); its warning is recorded from /rosout.
3. Collect ``samples`` /amcl_pose messages with distinct stamps after the pose was
   sent and compare each to the requested pose and covariance limits. AMCL does
   not publish while parked, so ``request_nomotion_update`` is called every 0.5 s
   (a filter update without motion; nothing moves).

It publishes only /initialpose, never a velocity or goal. With --dry-run it
checks the stop and exits. With --measure it publishes nothing: after the stop
check it compares 5 fresh AMCL poses to the given pose (arrival error at F75 or
HOME; the floor tape measurement is recorded separately). The output holds map coordinates: keep it outside the
repository.
"""
import argparse
import json
import math
import sys
from pathlib import Path

STOP_EPS = 0.001
MAX_GAP_NS = 180_000_000
MIN_SAMPLES = 10


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stopped(odom, stop_s):
    """odom: [(stamp_ns, v, w)] in arrival order. True if the last stop_s are quiet."""
    if len(odom) < 2:
        return False, 'no odometry'
    end = odom[-1][0]
    window = [o for o in odom if end - o[0] <= stop_s * 1e9]
    if odom[0][0] > end - stop_s * 1e9:
        return False, f'only {(end - odom[0][0]) / 1e9:.2f}s of odometry'
    if len(window) < MIN_SAMPLES:
        return False, f'{len(window)} samples < {MIN_SAMPLES}'
    gaps = [b[0] - a[0] for a, b in zip(window, window[1:])]
    if any(g <= 0 for g in gaps):
        return False, 'odometry stamps not increasing'
    if max(gaps) >= MAX_GAP_NS:
        return False, f'odometry gap {max(gaps) / 1e6:.1f} ms'
    moving = [o for o in window if abs(o[1]) >= STOP_EPS or abs(o[2]) >= STOP_EPS]
    if moving:
        return False, f'{len(moving)} moving samples in the last {stop_s}s'
    return True, f'{len(window)} quiet samples over {stop_s}s'


def compare(target, poses, pos_tol=0.02, yaw_tol=0.03, cov_max=0.0025):
    """target (x, y, yaw); poses [(stamp_ns, x, y, yaw, cov_xx, cov_yy)]."""
    rows, problems = [], []
    if len({p[0] for p in poses}) != len(poses):
        problems.append('duplicate AMCL stamps')
    for stamp, x, y, yaw, cxx, cyy in poses:
        dp = math.hypot(x - target[0], y - target[1])
        dy = abs(wrap(yaw - target[2]))
        ok = dp <= pos_tol and dy <= yaw_tol and cxx <= cov_max and cyy <= cov_max
        rows.append(dict(stamp_ns=stamp, x=x, y=y, yaw=yaw, cov_xx=cxx, cov_yy=cyy,
                         pos_err_m=round(dp, 4), yaw_err_rad=round(dy, 4), ok=ok))
        if not ok:
            problems.append(f'{stamp}: {dp:.3f} m, {dy:.3f} rad, cov {cxx:.4f}/{cyy:.4f}')
    return dict(ok=not problems and bool(poses), samples=rows, problems=problems,
                limits=dict(pos_m=pos_tol, yaw_rad=yaw_tol, cov_max=cov_max))


def publish(pub, stamp_ns, a):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    msg.pose.pose.position.x, msg.pose.pose.position.y = a.x, a.y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(a.yaw / 2), math.cos(a.yaw / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.15 ** 2
    msg.pose.covariance[35] = math.radians(12) ** 2
    pub.publish(msg)


def run(a):
    import time
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Log
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
    rclpy.init()
    node = rclpy.create_node('amr_initial_pose_check')
    odom, amcl, warns, sent = [], [], [], [None]
    st = lambda h: h.stamp.sec * 1_000_000_000 + h.stamp.nanosec
    node.create_subscription(Odometry, 'odom', lambda m: odom.append(
        (st(m.header), m.twist.twist.linear.x, m.twist.twist.angular.z)), qos_profile_sensor_data)

    def on_amcl(m):
        if sent[0] is None:
            return
        c = m.pose.covariance
        amcl.append((st(m.header), m.pose.pose.position.x, m.pose.pose.position.y,
                     yaw_of(m.pose.pose.orientation), c[0], c[7]))
    latched = QoSProfile(depth=5, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
    node.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', on_amcl, latched)
    node.create_subscription(Log, 'rosout', lambda m: warns.append(m.msg)
                             if 'amcl' in m.name and 'initial pose' in m.msg.lower() else None, 50)
    pub = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
    from std_srvs.srv import Empty
    nomotion = node.create_client(Empty, 'request_nomotion_update')
    spin = lambda s: [rclpy.spin_once(node, timeout_sec=0.05) for _ in range(int(s / 0.05))]
    result = dict(target=dict(x=a.x, y=a.y, yaw=a.yaw))
    try:
        spin(a.stop_s + 1.0)
        ok, why = stopped(odom, a.stop_s)
        result['stop'] = dict(ok=ok, detail=why)
        if not ok or a.dry_run:
            return result, 0 if ok else 1
        if a.measure:
            sent[0] = odom[-1][0]
            result['mode'] = 'measure (no publish)'
        else:
            result['mode'] = 'initialpose'
            publish(pub, odom[-1][0], a)
            sent[0] = odom[-1][0]
            result['initialpose_stamp_ns'] = sent[0]
        deadline = time.monotonic() + a.timeout
        last_request, requests = 0.0, 0
        while time.monotonic() < deadline:
            if time.monotonic() - last_request >= 0.5 and nomotion.service_is_ready():
                nomotion.call_async(Empty.Request())
                last_request, requests = time.monotonic(), requests + 1
            rclpy.spin_once(node, timeout_sec=0.05)
            fresh = []
            for p in amcl:
                if p[0] >= sent[0] and p[0] not in {f[0] for f in fresh}:
                    fresh.append(p)
            if len(fresh) >= a.samples:
                break
        ok2, why2 = stopped(odom, a.stop_s)
        result['still_stopped_after'] = dict(ok=ok2, detail=why2)
        result['amcl'] = compare((a.x, a.y, a.yaw), fresh[:a.samples], a.pos_tol, a.yaw_tol, a.cov_max)
        result['amcl']['received'] = len(fresh)
        result['nomotion_requests'] = requests
        result['amcl_initial_pose_warnings'] = warns
        good = result['amcl']['ok'] and len(fresh) >= a.samples and ok2
        return result, 0 if good else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    p = argparse.ArgumentParser(description='stop check, one initial pose, 5 AMCL samples')
    p.add_argument('--x', type=float, required=True)
    p.add_argument('--y', type=float, required=True)
    p.add_argument('--yaw', type=float, required=True)
    p.add_argument('--stop-s', type=float, default=2.0)
    p.add_argument('--samples', type=int, default=5)
    p.add_argument('--pos-tol', type=float, default=0.02)
    p.add_argument('--yaw-tol', type=float, default=0.03)
    p.add_argument('--cov-max', type=float, default=0.0025)
    p.add_argument('--timeout', type=float, default=30.0)
    p.add_argument('--dry-run', action='store_true', help='only check the stop, publish nothing')
    p.add_argument('--measure', action='store_true', help='publish nothing, compare 5 AMCL poses')
    p.add_argument('--out', required=True)
    a = p.parse_args(argv)
    out = Path(a.out).resolve()
    if any((d / '.git').exists() for d in out.parents):
        raise SystemExit('refusing to write map coordinates inside a git checkout')
    result, code = run(a)
    text = json.dumps(result, ensure_ascii=False, indent=1)
    print(text)
    with open(out, 'x') as f:
        f.write(text + '\n')
    out.chmod(0o600)
    return code


if __name__ == '__main__':
    sys.exit(main())
