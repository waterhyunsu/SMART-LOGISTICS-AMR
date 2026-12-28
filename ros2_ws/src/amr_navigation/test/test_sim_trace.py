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
