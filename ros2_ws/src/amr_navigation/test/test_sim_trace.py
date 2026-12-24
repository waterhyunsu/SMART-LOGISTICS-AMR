"""sim_trace wraps only the checked input subscription. Fake node, no ROS."""
import sys
import types
from types import SimpleNamespace as NS

from amr_navigation import sim_trace


def test_wrapper_records_checked_and_terminal(monkeypatch):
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

    def verify(node, process, interrupt, round_trip=False):
        node.create_subscription('TwistStamped', trial.INPUT, lambda m: None, 10)
        node.create_subscription('Odometry', '/odom', lambda m: None, 1)
        msg = NS(header=NS(stamp=NS(sec=2, nanosec=5)), twist=NS(linear=NS(x=.1), angular=NS(z=.2)))
        subs[trial.INPUT](msg)
        status = NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=[1] * 16)), status=5)])
        subs[trial.ACTION + 'status'](status)
        subs[trial.ACTION + 'status'](status)
        return 'ok'

    trial = NS(verify=verify, INPUT='/guard_sim/checked', ACTION='/navigate_to_pose/_action/')
    rows = []
    sim_trace.install(trial, rows)
    node = Node()
    assert trial.verify(node, None, True) == 'ok'
    assert [r['topic'] for r in rows] == ['checked', 'terminal']
    assert rows[0]['stamp_ns'] == 2_000_000_005 and rows[1]['status'] == 5
    assert '/odom' in subs and node.create_subscription.__name__ == 'create_subscription'
