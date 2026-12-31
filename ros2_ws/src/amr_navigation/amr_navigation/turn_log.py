"""Record how much the robot actually turns during one leg (subscribe /odom only).

python3 -m amr_navigation.turn_log --out PRIVATE.json [--expected 3.14159]
    start before the goal is sent, stop with Ctrl+C after the stop is confirmed

Reports two totals from the odometry of this leg:
- turn_yaw_rad: sum of |change of odometry yaw| between consecutive samples
- turn_cmd_rad: integral of |measured angular velocity| over header time
and the extra turn beyond ``expected`` (pi per leg for the F75 round trip).
Nothing is published.
"""
import argparse
import json
import math
import sys
from pathlib import Path


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def totals(samples, expected=math.pi):
    """samples: [(stamp_ns, yaw, wz)] in arrival order."""
    if len(samples) < 2:
        return dict(samples=len(samples), problems=['fewer than 2 odometry samples'])
    yaw_sum = cmd_sum = 0.0
    problems, max_gap = [], 0
    for (t0, y0, w0), (t1, y1, w1) in zip(samples, samples[1:]):
        dt = t1 - t0
        if dt <= 0:
            problems.append('odometry stamps not increasing')
            continue
        max_gap = max(max_gap, dt)
        yaw_sum += abs(math.atan2(math.sin(y1 - y0), math.cos(y1 - y0)))
        cmd_sum += 0.5 * (abs(w0) + abs(w1)) * dt / 1e9
    net = math.atan2(math.sin(samples[-1][1] - samples[0][1]), math.cos(samples[-1][1] - samples[0][1]))
    turn = max(yaw_sum, cmd_sum)
    return dict(samples=len(samples), duration_s=round((samples[-1][0] - samples[0][0]) / 1e9, 3),
                turn_yaw_rad=round(yaw_sum, 4), turn_cmd_rad=round(cmd_sum, 4),
                turn_rad=round(turn, 4), net_yaw_change_rad=round(net, 4),
                expected_rad=round(expected, 4), extra_rad=round(turn - expected, 4),
                max_gap_ms=round(max_gap / 1e6, 1), problems=sorted(set(problems)))


def main(argv=None):
    p = argparse.ArgumentParser(description='record the actual turn of one leg')
    p.add_argument('--out', required=True)
    p.add_argument('--expected', type=float, default=math.pi)
    a = p.parse_args(argv)
    out = Path(a.out).resolve()
    if any((d / '.git').exists() for d in out.parents):
        raise SystemExit('refusing to write inside a git checkout')
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = rclpy.create_node('amr_turn_log')
    samples = []
    node.create_subscription(Odometry, 'odom', lambda m: samples.append(
        (m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec,
         yaw_of(m.pose.pose.orientation), m.twist.twist.angular.z)), qos_profile_sensor_data)
    print('recording /odom turn, Ctrl+C after the stop is confirmed', file=sys.stderr)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    result = totals(samples, a.expected)
    text = json.dumps(result, ensure_ascii=False, indent=1)
    print(text)
    with open(out, 'x') as f:
        f.write(text + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
