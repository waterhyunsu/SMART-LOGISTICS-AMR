"""Record what A's Gazebo guard trial receives, without editing trial.py.

Run from the repository root exactly like ``experiments.nav2_guard_sim.trial``
plus ``--trace out.csv``. The wrapper only observes on the same node:

* every message on the trial's checked input (header stamp, v, w),
* the first terminal status of each NavigateToPose goal.

It adds no node, publisher or subscriber on the velocity path, so the trial's
own endpoint checks are unchanged. The CSV feeds ``amr_navigation.stop_evidence``.
"""
import csv
import sys
from time import monotonic

TERMINAL = {4, 5, 6}


def publisher_hex(info):
    """rclpy MessageInfo may be an object or a mapping. '' when unavailable."""
    gid = getattr(info, 'publisher_gid', None)
    if gid is None and isinstance(info, dict):
        gid = info.get('publisher_gid')
    try:
        return bytes(gid).hex() if gid is not None else ''
    except (TypeError, ValueError):
        return ''


def install(trial, rows):
    original = trial.verify

    def traced(node, process, interrupt, round_trip=False):
        from action_msgs.msg import GoalStatusArray
        from rclpy.qos import qos_profile_action_status_default
        create = node.create_subscription
        seen = set()

        def on_status(msg):
            for entry in msg.status_list:
                goal = bytes(entry.goal_info.goal_id.uuid)
                if entry.status in TERMINAL and goal not in seen:
                    seen.add(goal)
                    rows.append(dict(topic='terminal', received=monotonic(), stamp_ns=0,
                                     v=0., w=0., status=entry.status, publisher=''))

        create(GoalStatusArray, trial.ACTION + 'status', on_status,
               qos_profile_action_status_default)

        def wrapped_create(kind, topic, callback, *args, **kwargs):
            if topic != trial.INPUT:
                return create(kind, topic, callback, *args, **kwargs)

            def observe(msg, info=None):
                s = msg.header.stamp
                rows.append(dict(topic='checked', received=monotonic(),
                                 stamp_ns=s.sec * 1_000_000_000 + s.nanosec,
                                 v=msg.twist.linear.x, w=msg.twist.angular.z, status='',
                                 publisher=publisher_hex(info)))
                return callback(msg)
            return create(kind, topic, observe, *args, **kwargs)

        node.create_subscription = wrapped_create
        try:
            return original(node, process, interrupt, round_trip)
        finally:
            node.create_subscription = create

    trial.verify = traced


def main():
    if '--trace' not in sys.argv:
        raise SystemExit('add --trace OUT.csv')
    i = sys.argv.index('--trace')
    out = sys.argv[i + 1]
    del sys.argv[i:i + 2]
    from experiments.nav2_guard_sim import trial
    rows = []
    install(trial, rows)
    try:
        trial.main()
    finally:
        with open(out, 'x', newline='') as sink:
            writer = csv.DictWriter(sink, fieldnames=['topic', 'received', 'stamp_ns', 'v', 'w',
                                                      'status', 'publisher'])
            writer.writeheader()
            writer.writerows(rows)
        print(f'trace: {len(rows)} rows -> {out}', file=sys.stderr)


if __name__ == '__main__':
    main()
