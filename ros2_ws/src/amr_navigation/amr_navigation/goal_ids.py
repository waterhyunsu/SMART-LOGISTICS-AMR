"""Parent/child goal IDs and velocity publishers per NavigateToPose goal.

Input rows (``sim_trace --ids`` or ``goal_ids record``):
``kind,received,action,goal,status,topic,nodes``
- kind ``goal``/``child``: a status change of a NavigateToPose / FollowPath goal
- kind ``graph``: stamped velocity topic owners seen at a parent terminal

python3 -m amr_navigation.goal_ids summary IDS.csv
python3 -m amr_navigation.goal_ids record --out IDS.csv --seconds 600   # status topics only

The recorder subscribes to the two action status topics only. It adds no
velocity subscriber and sends no goal. A graph owner list is not per-message
sender proof.
"""
import csv
import json
import sys

TERMINAL = {4, 5, 6}
NAMES = {1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED',
         6: 'ABORTED'}
FIELDS = ['kind', 'received', 'action', 'goal', 'status', 'topic', 'nodes']


def load(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        row['received'] = float(row['received'])
        row['status'] = int(row['status']) if row['status'] not in ('', None) else None
    if any(a['received'] > b['received'] for a, b in zip(rows, rows[1:])):
        raise ValueError('receipt time regresses')
    return rows


def summarize(rows):
    """Attribute each child to the parent active when the child first appeared."""
    parents, order, children = {}, [], {}
    active = None
    snapshots = []
    for row in rows:
        kind = row['kind']
        if kind == 'goal':
            p = parents.get(row['goal'])
            if p is None:
                p = parents[row['goal']] = dict(goal=row['goal'], statuses=[], children=[],
                                                terminal_at=None, graph={})
                order.append(row['goal'])
            p['statuses'].append(NAMES.get(row['status'], row['status']))
            if row['status'] in TERMINAL and p['terminal_at'] is None:
                p['terminal_at'] = row['received']
                if active == row['goal']:
                    active = None
                snapshots.append(row['goal'])
            elif row['status'] not in TERMINAL:
                active = row['goal']
        elif kind == 'child':
            c = children.get(row['goal'])
            if c is None:
                owner = active
                c = children[row['goal']] = dict(goal=row['goal'], parent=owner, statuses=[],
                                                 terminal_at=None, first=row['received'])
                if owner:
                    parents[owner]['children'].append(row['goal'])
            c['statuses'].append(NAMES.get(row['status'], row['status']))
            if row['status'] in TERMINAL and c['terminal_at'] is None:
                c['terminal_at'] = row['received']
        elif kind == 'graph' and snapshots:
            parents[snapshots[-1]]['graph'][row['topic']] = row['nodes'].split('|') if row['nodes'] else []
    out = []
    for goal in order:
        p = parents[goal]
        issues = []
        kids = [children[c] for c in p['children']]
        for c in kids:
            if c['terminal_at'] is None:
                issues.append(f'child {c["goal"][:8]} never terminal')
            elif p['terminal_at'] is not None and c['terminal_at'] > p['terminal_at'] + 1.0:
                issues.append(f'child {c["goal"][:8]} terminal {c["terminal_at"] - p["terminal_at"]:.3f}s after parent')
            if p['terminal_at'] is not None and c['first'] > p['terminal_at']:
                issues.append(f'child {c["goal"][:8]} started after parent terminal')
        if p['terminal_at'] is None:
            issues.append('parent never terminal')
        if goal in [c['goal'] for c in children.values()]:
            issues.append('parent and child share a UUID')
        out.append(dict(goal=goal, statuses=p['statuses'], final=p['statuses'][-1] if p['statuses'] else None,
                        children=[dict(goal=c['goal'], statuses=c['statuses'],
                                       final=c['statuses'][-1]) for c in kids],
                        graph_at_terminal=p['graph'], issues=issues))
    orphans = [c['goal'] for c in children.values() if c['parent'] is None]
    goals = [p['goal'] for p in out]
    return dict(parents=out, orphan_children=orphans,
                distinct_parent_uuids=len(set(goals)) == len(goals))


def record(out, seconds, parent='/navigate_to_pose/_action/status',
           child='/follow_path/_action/status'):
    import time
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from rclpy.qos import qos_profile_action_status_default
    rclpy.init()
    node = rclpy.create_node('amr_goal_id_recorder')
    rows, last = [], {}

    def snap(received):
        # Any velocity-like topic: TwistStamped or Twist, or a cmd_vel name.
        # Owners carry their type so a Twist/TwistStamped mix is visible.
        for name, types in sorted(node.get_topic_names_and_types()):
            if 'cmd_vel' not in name and not any(t.startswith('geometry_msgs/msg/Twist') for t in types):
                continue
            owners = sorted(f'{p.node_name}:{p.topic_type.rsplit("/", 1)[-1]}'
                            for p in node.get_publishers_info_by_topic(name))
            rows.append(dict(kind='graph', received=received, action='', goal='', status='',
                             topic=name, nodes='|'.join(owners)))

    def handler(kind):
        def on(msg):
            received = time.monotonic()
            for e in msg.status_list:
                goal = bytes(e.goal_info.goal_id.uuid).hex()
                if last.get((kind, goal)) != e.status:
                    first_terminal = (kind == 'goal' and e.status in TERMINAL
                                      and last.get((kind, goal)) not in TERMINAL)
                    last[(kind, goal)] = e.status
                    rows.append(dict(kind=kind, received=received, action=kind, goal=goal,
                                     status=e.status, topic='', nodes=''))
                    if first_terminal:
                        snap(received)
        return on

    node.create_subscription(GoalStatusArray, parent, handler('goal'), qos_profile_action_status_default)
    node.create_subscription(GoalStatusArray, child, handler('child'), qos_profile_action_status_default)
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        with open(out, 'x', newline='') as sink:
            writer = csv.DictWriter(sink, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        node.destroy_node()
        rclpy.try_shutdown()
    print(f'ids: {len(rows)} rows -> {out}', file=sys.stderr)


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('summary')
    s.add_argument('csv')
    r = sub.add_parser('record')
    r.add_argument('--out', required=True)
    r.add_argument('--seconds', type=float, required=True)
    a = parser.parse_args(argv)
    if a.cmd == 'summary':
        print(json.dumps(summarize(load(a.csv)), ensure_ascii=False, indent=1))
    else:
        record(a.out, a.seconds)
    return 0


if __name__ == '__main__':
    sys.exit(main())
