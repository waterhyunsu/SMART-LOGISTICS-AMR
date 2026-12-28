import csv

from amr_navigation.goal_ids import FIELDS, load, summarize


def rows(*items):
    out = []
    for t, (kind, goal, status, topic, nodes) in enumerate(items):
        out.append(dict(kind=kind, received=float(t), action=kind, goal=goal, status=status,
                        topic=topic, nodes=nodes))
    return out


def test_normal_then_separate_home():
    s = summarize(rows(('goal', 'p1', 2, '', ''), ('child', 'c1', 2, '', ''),
                       ('child', 'c1', 4, '', ''), ('goal', 'p1', 4, '', ''),
                       ('graph', '', None, '/cmd_vel_nav', 'behavior_server|controller_server'),
                       ('goal', 'p2', 2, '', ''), ('child', 'c2', 2, '', ''),
                       ('child', 'c2', 4, '', ''), ('goal', 'p2', 4, '', '')))
    p1, p2 = s['parents']
    assert p1['final'] == 'SUCCEEDED' and [c['goal'] for c in p1['children']] == ['c1']
    assert p1['graph_at_terminal'] == {'/cmd_vel_nav': ['behavior_server', 'controller_server']}
    assert [c['goal'] for c in p2['children']] == ['c2'] and not p1['issues'] and not p2['issues']
    assert s['distinct_parent_uuids'] and not s['orphan_children']


def test_child_left_running_or_started_late_is_reported():
    s = summarize(rows(('goal', 'p1', 2, '', ''), ('child', 'c1', 2, '', ''),
                       ('goal', 'p1', 5, '', ''), ('child', 'c9', 2, '', '')))
    p = s['parents'][0]
    assert p['final'] == 'CANCELED' and any('never terminal' in i for i in p['issues'])
    assert s['orphan_children'] == ['c9']


def test_child_terminal_long_after_parent():
    s = summarize(rows(('goal', 'p1', 2, '', ''), ('child', 'c1', 2, '', ''),
                       ('goal', 'p1', 6, '', ''), ('goal', 'x', 2, '', ''), ('goal', 'x', 2, '', ''),
                       ('child', 'c1', 6, '', '')))
    assert any('after parent' in i for i in s['parents'][0]['issues'])


def test_load_round_trip(tmp_path):
    p = tmp_path / 'ids.csv'
    with open(p, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows(('goal', 'p1', 2, '', ''), ('graph', '', '', '/cmd_vel', 'collision_monitor')))
    loaded = load(p)
    assert loaded[0]['status'] == 2 and loaded[1]['status'] is None
