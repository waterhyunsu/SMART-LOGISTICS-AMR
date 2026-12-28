"""sim_trace wraps only the checked input subscription. Fake node, no ROS."""
import sys

import pytest
import types
from types import SimpleNamespace as NS

from amr_navigation import sim_trace


@pytest.mark.parametrize('circuit', [False, True])
def test_wrapper_records_checked_and_terminal(monkeypatch, circuit):
    fake_msgs = types.ModuleType('action_msgs.msg')
    fake_msgs.GoalStatusArray = object
    fake_qos = types.ModuleType('rclpy.qos')
    fake_qos.qos_profile_action_status_default = 'qos'
    for name, module in (('action_msgs', types.ModuleType('action_msgs')),
                         ('action_msgs.msg', fake_msgs), ('rclpy', types.ModuleType('rclpy')),
                         ('rclpy.qos', fake_qos)):
        monkeypatch.setitem(sys.modules, name, module)
    subs = {}

    class Node:
        def create_subscription(self, kind, topic, callback, qos):
            subs[topic] = callback

    def verify(node, process, interrupt, round_trip=False, config=None):
        assert bool(config) == circuit
        callback = (lambda m, info: info) if circuit else (lambda m: None)
        node.create_subscription('TwistStamped', trial.INPUT, callback, 10)
        node.create_subscription('Odometry', '/odom', lambda m: None, 1)
        msg = NS(header=NS(stamp=NS(sec=2, nanosec=5)), twist=NS(linear=NS(x=.1), angular=NS(z=.2)))
        info = {'publisher_gid': bytes(range(16))}
        assert subs[trial.INPUT](msg, info) is (info if circuit else None)
        status = NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=[1] * 16)), status=5)])
        subs[trial.ACTION + 'status'](status)
        subs[trial.ACTION + 'status'](status)
        return 'ok'

    trial = NS(verify=verify, INPUT='/guard_sim/checked', ACTION='/navigate_to_pose/_action/')
    rows = []
    sim_trace.install(trial, rows)
    node = Node()
    args = (False, {'demo': True}) if circuit else ()
    assert trial.verify(node, None, True, *args) == 'ok'
    assert rows[0]['publisher'] == bytes(range(16)).hex()
    assert [r['topic'] for r in rows] == ['checked', 'terminal']
    assert rows[0]['stamp_ns'] == 2_000_000_005 and rows[1]['status'] == 5
    assert '/odom' in subs and node.create_subscription.__name__ == 'create_subscription'


@pytest.mark.parametrize('gid', [None, 42, b'', b'no', bytes(16), bytes(24)])
def test_unknown_publisher_stays_unknown(gid):
    assert sim_trace.publisher_hex(NS(publisher_gid=gid)) == ''


def test_ids_log_parent_child_changes_and_terminal_graph(monkeypatch):
    fake_msgs = types.ModuleType('action_msgs.msg')
    fake_msgs.GoalStatusArray = object
    fake_qos = types.ModuleType('rclpy.qos')
    fake_qos.qos_profile_action_status_default = 'qos'
    for name, module in (('action_msgs', types.ModuleType('action_msgs')),
                         ('action_msgs.msg', fake_msgs), ('rclpy', types.ModuleType('rclpy')),
                         ('rclpy.qos', fake_qos)):
        monkeypatch.setitem(sys.modules, name, module)
    subs = {}
    stamped = 'geometry_msgs/msg/TwistStamped'

    class Node:
        def create_subscription(self, kind, topic, callback, qos):
            subs[topic] = callback

        def get_topic_names_and_types(self):
            return [('/cmd_vel_nav', [stamped]), ('/odom', ['nav_msgs/msg/Odometry']),
                    ('/guard_sim/wheels', ['geometry_msgs/msg/Twist'])]

        def get_publishers_info_by_topic(self, name):
            owners = {'/cmd_vel_nav': ['controller_server', 'behavior_server', 'docking_server'],
                      '/guard_sim/wheels': ['guard_trial']}
            return [NS(node_name=n) for n in owners[name]]

    def status(uuid, code):
        return NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=[uuid] * 16)), status=code)])

    def verify(node, *args):
        parent = subs[trial.ACTION + 'status']
        child = subs[trial.PATH_STATUS]
        parent(status(1, 2))
        child(status(7, 2))
        child(status(7, 2))  # repeat is not a change
        child(status(7, 4))
        parent(status(1, 4))
        parent(status(1, 4))  # terminal once, one graph snapshot
        return 'ok'

    trial = NS(verify=verify, INPUT='/guard_sim/checked', ACTION='/navigate_to_pose/_action/',
               PATH_STATUS='/follow_path/_action/status', OUTPUT='/guard_sim/wheels')
    rows, ids = [], []
    sim_trace.install(trial, rows, ids)
    assert trial.verify(Node()) == 'ok'
    changes = [(r['kind'], r['goal'][:2], r['status']) for r in ids if r['kind'] != 'graph']
    assert changes == [('goal', '01', 2), ('child', '07', 2), ('child', '07', 4), ('goal', '01', 4)]
    graph = {r['topic']: r['nodes'] for r in ids if r['kind'] == 'graph'}
    assert graph == {'/cmd_vel_nav': 'behavior_server|controller_server|docking_server',
                     '/guard_sim/wheels': 'guard_trial'}
    assert [r['topic'] for r in rows] == ['terminal']


def test_without_ids_no_child_subscription(monkeypatch):
    fake_msgs = types.ModuleType('action_msgs.msg')
    fake_msgs.GoalStatusArray = object
    fake_qos = types.ModuleType('rclpy.qos')
    fake_qos.qos_profile_action_status_default = 'qos'
    for name, module in (('action_msgs', types.ModuleType('action_msgs')),
                         ('action_msgs.msg', fake_msgs), ('rclpy', types.ModuleType('rclpy')),
                         ('rclpy.qos', fake_qos)):
        monkeypatch.setitem(sys.modules, name, module)
    subs = {}

    class Node:
        def create_subscription(self, kind, topic, callback, qos):
            subs[topic] = callback

    trial = NS(verify=lambda node: 'ok', INPUT='/x', ACTION='/navigate_to_pose/_action/',
               PATH_STATUS='/follow_path/_action/status')
    sim_trace.install(trial, [])
    trial.verify(Node())
    assert '/follow_path/_action/status' not in subs


def test_group_sigint_targets_launch_group(monkeypatch):
    import signal as sig
    sent = []
    monkeypatch.setattr(sim_trace.os, 'killpg', lambda pid, s: sent.append(('group', pid, s)))

    class Launch:
        pid = 4242

        def send_signal(self, s):
            sent.append(('one', s))

    def finish_launch(launch, gazebo):
        launch.send_signal(sig.SIGINT)
        launch.send_signal(sig.SIGTERM)
        return gazebo

    trial = NS(finish_launch=finish_launch)
    sim_trace.group_sigint(trial)
    assert trial.finish_launch(Launch(), 'gz') == 'gz'
    assert sent == [('group', 4242, sig.SIGINT), ('one', sig.SIGTERM)]
