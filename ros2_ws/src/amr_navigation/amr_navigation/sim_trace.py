"""Record what A's Gazebo guard trial receives, without editing trial.py.

Run from the repository root exactly like ``experiments.nav2_guard_sim.trial``
plus ``--trace out.csv``. The wrapper only observes on the same node:

* every message on the trial's checked input (header stamp, v, w),
* the first terminal status of each NavigateToPose goal.

It adds no node, publisher or subscriber on the velocity path, so the trial's
own endpoint checks are unchanged. The CSV feeds ``amr_navigation.stop_evidence``.
"""
import csv
from inspect import signature
import sys
from time import monotonic

TERMINAL = {4, 5, 6}


def publisher_hex(info):
    """rclpy MessageInfo may be an object or a mapping. '' when unavailable."""
    gid = getattr(info, 'publisher_gid', None)
    if gid is None and isinstance(info, dict):
        gid = info.get('publisher_gid')
    try:
        if not isinstance(gid, (bytes, bytearray, list, tuple, memoryview)):
            return ''
        data = bytes(gid)
        return data.hex() if len(data) in (16, 24) and any(data) else ''
    except (TypeError, ValueError, OverflowError):
        return ''


def install(trial, rows):
    original = trial.verify

    def traced(node, *verify_args, **verify_kwargs):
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

            # Jazzy selects the one-argument callback if info has a default.
            # Older trials only take msg. Never retry on a callback TypeError.
            try:
                signature(callback).bind(object(), object())
                with_info = True
            except TypeError:
                with_info = False

            def observe(msg, info):
                s = msg.header.stamp
                rows.append(dict(topic='checked', received=monotonic(),
                                 stamp_ns=s.sec * 1_000_000_000 + s.nanosec,
                                 v=msg.twist.linear.x, w=msg.twist.angular.z, status='',
                                 publisher=publisher_hex(info)))
                return callback(msg, info) if with_info else callback(msg)
            return create(kind, topic, observe, *args, **kwargs)

        node.create_subscription = wrapped_create
        try:
            result = original(node, *verify_args, **verify_kwargs)
            print('trial.verify passed, awaiting launch shutdown and final checks', file=sys.stderr)
            return result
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
