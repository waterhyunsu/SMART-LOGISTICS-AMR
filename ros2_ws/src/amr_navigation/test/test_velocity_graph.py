"""Graph rules for the docking options. The stock case is the 12/24 공용 PC graph."""
from amr_navigation.velocity_graph import evaluate

S = 'geometry_msgs/msg/TwistStamped'


def graph(nav_pubs, final_pubs, smoothed=('velocity_smoother',)):
    return {'/cmd_vel_nav': dict(pubs=[(n, S) for n in nav_pubs], subs=[('velocity_smoother', S)]),
            '/cmd_vel_smoothed': dict(pubs=[(n, S) for n in smoothed], subs=[('collision_monitor', S)]),
            '/cmd_vel': dict(pubs=[(n, S) for n in final_pubs], subs=[])}


NAV = ['controller_server'] + ['behavior_server'] * 5
NODES = {'controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor'}


def test_stock_reports_bypass():
    r = evaluate(graph(NAV, ['collision_monitor', 'docking_server']), NODES | {'docking_server'}, 'stock')
    assert r['ok'] and r['docking_publishes'] == ['/cmd_vel'] and r['notes']
    assert not evaluate(graph(NAV, ['collision_monitor', 'docking_server']),
                        NODES | {'docking_server'}, 'remap')['ok']


def test_remap_passes_only_with_docking_on_cmd_vel_nav():
    r = evaluate(graph(NAV + ['docking_server'], ['collision_monitor']), NODES | {'docking_server'}, 'remap')
    assert r['ok'], r['problems']
    assert not evaluate(graph(NAV, ['collision_monitor']), NODES, 'remap')['ok']


def test_exclude_passes_only_without_docking():
    assert evaluate(graph(NAV, ['collision_monitor']), NODES, 'exclude')['ok']
    assert not evaluate(graph(NAV, ['collision_monitor']), NODES | {'docking_server'}, 'exclude')['ok']
    assert not evaluate(graph(NAV + ['docking_server'], ['collision_monitor']),
                        NODES | {'docking_server'}, 'exclude')['ok']


def test_partial_or_wrong_graph_fails():
    assert not evaluate(graph(['behavior_server'] * 5, ['collision_monitor']), NODES, 'exclude')['ok']
    assert not evaluate(graph(NAV, []), NODES, 'exclude')['ok']
    assert not evaluate(graph(NAV, ['collision_monitor'], smoothed=()), NODES, 'exclude')['ok']
    g = graph(NAV, ['collision_monitor'])
    g['/cmd_vel']['pubs'] = [('collision_monitor', 'geometry_msgs/msg/Twist')]
    assert not evaluate(g, NODES, 'exclude')['ok']
    g = graph(NAV + ['teleop'], ['collision_monitor'])
    assert not evaluate(g, NODES, 'exclude')['ok']
