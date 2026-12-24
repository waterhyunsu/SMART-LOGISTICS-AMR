"""Nav2StopObserver with a fake node and fake messages. No ROS required."""
import inspect
import uuid
from types import SimpleNamespace as NS

import pytest

from amr_navigation.stop_observer import Nav2StopObserver, publisher_gid

GID = uuid.uuid4().bytes


class Node:
    def __init__(self, odom_publishers=1):
        self.subs = {}
        self.odom_publishers = odom_publishers

    def create_subscription(self, kind, topic, callback, qos):
        assert topic not in self.subs
        self.subs[topic] = callback

    def resolve_topic_name(self, name):
        return '/' + name

    def get_publishers_info_by_topic(self, topic):
        assert topic == '/odom'
        return [NS(endpoint_gid=uuid.uuid4().bytes) for _ in range(self.odom_publishers)]


class Clock:
    t = 0.

    def __call__(self):
        return self.t


def twist(stamp, v=0., w=0.):
    return NS(header=NS(stamp=NS(sec=0, nanosec=stamp)),
              twist=NS(linear=NS(x=v, y=0., z=0.), angular=NS(x=0., y=0., z=w)))


def status(goal, state):
    return NS(status_list=[NS(goal_info=NS(goal_id=NS(uuid=list(goal))), status=state)])


@pytest.fixture
def setup():
    node, clock, odom = Node(), Clock(), []
    obs = Nav2StopObserver(node, decel_lin=.5, decel_ang=1., frequency=20., clock=clock,
                           on_odom=lambda m, g: odom.append(g),
                           types=dict(status=0, twist=0, odom=0, status_qos=0, sensor_qos=0))
    return node, clock, obs, odom


def test_subscribes_only_and_reports_full_cancel(setup):
    node, clock, obs, odom = setup
    assert {'navigate_to_pose/_action/status', 'follow_path/_action/status', 'cmd_vel_nav',
            'cmd_vel_smoothed', 'cmd_vel', 'odom'} <= set(node.subs)
    assert obs.report(local_queue_empty=True)['reasons'] == ['no bound goal']
    goal, child = uuid.uuid4(), uuid.uuid4().bytes
    obs.bind(goal.hex)
    info = NS(publisher_gid=GID)
    node.subs['navigate_to_pose/_action/status'](status(goal.bytes, 2), info)
    node.subs['follow_path/_action/status'](status(child, 2), info)
    node.subs['cmd_vel_nav'](twist(9, .16), NS(publisher_gid=GID))
    for topic in ('cmd_vel_smoothed', 'cmd_vel'):
        node.subs[topic](twist(9, .16), NS(publisher_gid=GID))
    clock.t = .02
    node.subs['navigate_to_pose/_action/status'](status(goal.bytes, 5), NS(publisher_gid=GID))
    node.subs['cmd_vel_nav'](twist(10), NS(publisher_gid=GID))
    v, t = .16, .02
    while v > 1e-9:
        v, t = round(max(0., v - .025), 9), t + .05
        clock.t = t
        for topic in ('cmd_vel_smoothed', 'cmd_vel'):
            node.subs[topic](twist(10, v), NS(publisher_gid=GID))
    clock.t = t + .2
    waiting = obs.report(local_queue_empty=True)
    assert not waiting['no_active_goal']  # FollowPath still ACTIVE
    node.subs['follow_path/_action/status'](status(child, 5), info)
    done = obs.report(local_queue_empty=True)
    assert done['no_active_goal'] and done['no_pending_dispatch'], done['reasons']
    assert done['tail_counts'] == {'smoothed': 6, 'final': 6}
    node.subs['odom'](NS(), {'publisher_gid': GID})
    assert odom == [GID]


def test_rebind_discards_old_records_and_unbound_is_false(setup):
    node, clock, obs, _ = setup
    first = uuid.uuid4()
    obs.bind(first.hex)
    node.subs['navigate_to_pose/_action/status'](status(first.bytes, 4), NS(publisher_gid=GID))
    obs.bind(uuid.uuid4().hex)
    report = obs.report(local_queue_empty=True)
    assert not report['no_active_goal'] and 'parent goal not terminal' in report['reasons']
    with pytest.raises(ValueError):
        obs.bind('abc')


def test_odom_gid_requires_exactly_one_publisher():
    for count, expected in ((0, False), (1, True), (2, False)):
        obs = Nav2StopObserver(Node(count), decel_lin=.5, decel_ang=1., frequency=20.,
                               types=dict(status=0, twist=0, odom=0, status_qos=0, sensor_qos=0))
        assert bool(obs.odom_gid()) is expected


def test_side_axes_and_gid_helper(setup):
    node, _, obs, _ = setup
    obs.bind(uuid.uuid4().hex)
    msg = twist(5, .1)
    msg.twist.linear.y = .1
    node.subs['cmd_vel_nav'](msg, NS(publisher_gid=GID))
    assert obs.report(local_queue_empty=True)['no_pending_dispatch'] is False
    assert 'unexpected velocity axes upstream' in obs.report(local_queue_empty=True)['reasons']
    assert publisher_gid(None) == b'' and publisher_gid({'publisher_gid': [1, 2]}) == b'\x01\x02'


def test_jazzy_must_bind_callback_with_message_info(setup):
    node, _, _, _ = setup
    for callback in node.subs.values():
        signature = inspect.signature(callback)
        with pytest.raises(TypeError):
            signature.bind(object())
        signature.bind(object(), object())


@pytest.mark.parametrize('topic', ['navigate_to_pose/_action/status', 'follow_path/_action/status',
                                   'cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'])
@pytest.mark.parametrize('gid', [None, bytes(16), uuid.uuid4().bytes])
def test_missing_or_changed_gid_latches_failure(setup, topic, gid):
    node, clock, obs, _ = setup
    goal, child = uuid.uuid4(), uuid.uuid4()
    obs.bind(goal.hex)
    info = {'publisher_gid': GID}
    for name, key in [('navigate_to_pose/_action/status', goal),
                      ('follow_path/_action/status', child)]:
        node.subs[name](status(key.bytes, 2), info)
    for name in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'):
        node.subs[name](twist(9, .01), info)
    message = status(goal.bytes if topic.startswith('navigate') else child.bytes, 2)
    node.subs[topic](twist(9, .01) if topic.startswith('cmd_vel') else message,
                     {'publisher_gid': gid})
    clock.t = .02
    node.subs['follow_path/_action/status'](status(child.bytes, 4), info)
    node.subs['navigate_to_pose/_action/status'](status(goal.bytes, 4), info)
    for name in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'):
        node.subs[name](twist(10), info)
    clock.t = .3
    report = obs.report(local_queue_empty=True)
    assert not report['no_active_goal'] and not report['no_pending_dispatch']
    assert any('publisher' in reason for reason in report['reasons'])


def test_retained_terminal_and_lateral_command_do_not_clear(setup):
    node, _, obs, _ = setup
    goal = uuid.uuid4()
    obs.bind(goal.hex)
    info = {'publisher_gid': GID}
    node.subs['navigate_to_pose/_action/status'](status(goal.bytes, 4), info)
    msg = twist(9)
    msg.twist.angular.x = .1
    node.subs['cmd_vel'](msg, info)
    reasons = obs.report(local_queue_empty=True)['reasons']
    assert 'no active parent observed before terminal' in reasons
    assert 'unexpected velocity axes final' in reasons
    with pytest.raises(ValueError):
        obs.bind(goal.hex)


def test_unrelated_active_child_before_parent_cannot_supply_evidence(setup):
    node, _, obs, _ = setup
    obs.bind(uuid.uuid4().hex)
    info = {'publisher_gid': GID}
    node.subs['follow_path/_action/status'](status(uuid.uuid4().bytes, 2), info)
    reasons = obs.report(local_queue_empty=True)['reasons']
    assert 'child active before bound parent observed' in reasons
