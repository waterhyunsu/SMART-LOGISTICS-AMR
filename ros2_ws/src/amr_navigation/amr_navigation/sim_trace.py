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
import os
import signal
import sys
from time import monotonic

TERMINAL = {4, 5, 6}
STAMPED = 'geometry_msgs/msg/TwistStamped'
ID_FIELDS = ['kind', 'received', 'action', 'goal', 'status', 'topic', 'nodes']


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


def _snapshot(node, trial, ids, received):
    """Graph owners of every stamped velocity topic at a parent terminal."""
    try:
        topics = node.get_topic_names_and_types()
    except Exception as error:  # graph read failure is evidence, not a crash
        ids.append(dict(kind='graph', received=received, action='', goal='', status='',
                        topic='?', nodes='error:' + type(error).__name__))
        return
    output = getattr(trial, 'OUTPUT', None)
    for name, types in sorted(topics):
        if STAMPED not in types and name != output:
            continue
        try:
            owners = sorted(p.node_name for p in node.get_publishers_info_by_topic(name))
        except Exception as error:
            owners = ['error:' + type(error).__name__]
        ids.append(dict(kind='graph', received=received, action='', goal='', status='',
                        topic=name, nodes='|'.join(owners)))


def install(trial, rows, ids=None):
    """Record checked input rows. With ``ids``, also log every NavigateToPose and
    FollowPath status change by goal UUID and the stamped velocity publishers
    seen in the graph at each parent terminal. Only subscriptions are added."""
    original = trial.verify

    def traced(node, *verify_args, **verify_kwargs):
        from action_msgs.msg import GoalStatusArray
        from rclpy.qos import qos_profile_action_status_default
        create = node.create_subscription
        seen = set()

        last = {}

        def changes(action, msg, received):
            if ids is None:
                return
            for entry in msg.status_list:
                goal = bytes(entry.goal_info.goal_id.uuid).hex()
                if last.get((action, goal)) != entry.status:
                    last[(action, goal)] = entry.status
                    ids.append(dict(kind=action, received=received, action=action, goal=goal,
                                    status=entry.status, topic='', nodes=''))

        def on_status(msg):
            received = monotonic()
            changes('goal', msg, received)
            for entry in msg.status_list:
                goal = bytes(entry.goal_info.goal_id.uuid)
                if entry.status in TERMINAL and goal not in seen:
                    seen.add(goal)
                    rows.append(dict(topic='terminal', received=received, stamp_ns=0,
                                     v=0., w=0., status=entry.status, publisher=''))
                    if ids is not None:
                        _snapshot(node, trial, ids, received)

        create(GoalStatusArray, trial.ACTION + 'status', on_status,
               qos_profile_action_status_default)
        path_status = getattr(trial, 'PATH_STATUS', None)
        if ids is not None and path_status:
            create(GoalStatusArray, path_status,
                   lambda msg: changes('child', msg, monotonic()),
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


def group_sigint(trial):
    """Deliver the launch SIGINT to its whole process group, like Ctrl+C.

    ``ros2 launch`` assumes a SIGINT it receives also reached its children from
    the terminal and does not forward it. A SIGINT sent to the launch process
    alone therefore never reaches the nodes, which are escalated to SIGTERM
    after 5 s. Diagnostic for the trial only: trial.py itself is not edited.
    """
    original = trial.finish_launch

    def finish(launch, gazebo):
        plain = launch.send_signal

        def send(sig):
            if sig == signal.SIGINT:
                return os.killpg(launch.pid, signal.SIGINT)
            return plain(sig)
        launch.send_signal = send
        return original(launch, gazebo)

    trial.finish_launch = finish


def main():
    if '--trace' not in sys.argv:
        raise SystemExit('add --trace OUT.csv')
    i = sys.argv.index('--trace')
    out = sys.argv[i + 1]
    del sys.argv[i:i + 2]
    ids_out = None
    if '--ids' in sys.argv:
        j = sys.argv.index('--ids')
        ids_out = sys.argv[j + 1]
        del sys.argv[j:j + 2]
    grouped = '--group-sigint' in sys.argv
    if grouped:
        sys.argv.remove('--group-sigint')
    from experiments.nav2_guard_sim import trial
    if grouped:
        group_sigint(trial)
        print('launch SIGINT goes to the whole process group', file=sys.stderr)
    rows = []
    ids = [] if ids_out else None
    install(trial, rows, ids)
    try:
        trial.main()
    finally:
        with open(out, 'x', newline='') as sink:
            writer = csv.DictWriter(sink, fieldnames=['topic', 'received', 'stamp_ns', 'v', 'w',
                                                      'status', 'publisher'])
            writer.writeheader()
            writer.writerows(rows)
        print(f'trace: {len(rows)} rows -> {out}', file=sys.stderr)
        if ids_out:
            with open(ids_out, 'x', newline='') as sink:
                writer = csv.DictWriter(sink, fieldnames=ID_FIELDS)
                writer.writeheader()
                writer.writerows(ids)
            print(f'ids: {len(ids)} rows -> {ids_out}', file=sys.stderr)


if __name__ == '__main__':
    main()
