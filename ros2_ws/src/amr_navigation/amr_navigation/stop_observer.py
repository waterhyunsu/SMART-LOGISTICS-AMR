"""Attach D's stop evidence to an existing rclpy node. [초안-팀합의필요]

No new node and no publisher: only subscriptions on the caller's node, so it
runs in the same executor as A's FieldNavigation.step(). The caller binds one
Nav2 goal UUID at a time and reads ``report()`` for Observation fields.

Topics (relative names resolve in the node's namespace):
* ``navigate_to_pose/_action/status``: parent terminal for the bound goal
* ``<child>/_action/status``: FollowPath, behaviors and docking child goals
* ``cmd_vel_nav`` (upstream), ``cmd_vel_smoothed`` and ``cmd_vel`` (downstream)
* ``odom``: forwarded once per sample with the publisher GID for A's owner

Message types are imported lazily so the logic can be tested without ROS.
"""
from time import monotonic

from .stop_evidence import StopEvidence, TERMINAL, _valid_gid

CHILDREN = {'follow_path': 'follow_path', 'spin': 'spin', 'backup': 'backup',
            'drive_on_heading': 'drive_on_heading', 'assisted_teleop': 'assisted_teleop',
            'wait': 'wait', 'dock_robot': 'dock_robot', 'undock_robot': 'undock_robot'}
DOWNSTREAM = {'cmd_vel_smoothed': 'smoothed', 'cmd_vel': 'final'}


def publisher_gid(info):
    """bytes of the sender GID from rclpy MessageInfo, or b'' when unavailable."""
    gid = getattr(info, 'publisher_gid', None)
    if gid is None and isinstance(info, dict):
        gid = info.get('publisher_gid')
    try:
        return bytes(gid) if gid is not None and not isinstance(gid, int) else b''
    except (TypeError, ValueError, OverflowError):
        return b''


def _stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class Nav2StopObserver:
    def __init__(self, node, *, decel_lin, decel_ang, frequency, on_odom=None,
                 clock=monotonic, types=None):
        if types is None:
            from action_msgs.msg import GoalStatusArray
            from geometry_msgs.msg import TwistStamped
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
            types = dict(status=GoalStatusArray, twist=TwistStamped, odom=Odometry,
                         status_qos=qos_profile_action_status_default,
                         sensor_qos=qos_profile_sensor_data)
        self._node, self._clock, self._on_odom = node, clock, on_odom
        self._limits = dict(decel_lin=decel_lin, decel_ang=decel_ang, frequency=frequency)
        self.evidence = None
        self._goal = None
        self.problems = []
        sub = node.create_subscription
        sub(types['status'], 'navigate_to_pose/_action/status', self._parent, types['status_qos'])
        for topic, name in CHILDREN.items():
            sub(types['status'], topic + '/_action/status', self._child(name), types['status_qos'])
        sub(types['twist'], 'cmd_vel_nav', self._upstream, 10)
        for topic, name in DOWNSTREAM.items():
            sub(types['twist'], topic, self._downstream(name), 10)
        sub(types['odom'], 'odom', self._odom, types['sensor_qos'])

    def bind(self, goal_hex):
        """Start fresh evidence for one 32-hex goal. Earlier records never carry over."""
        evidence = StopEvidence(goal_hex, downstream=tuple(DOWNSTREAM.values()), **self._limits)
        goal = bytes.fromhex(goal_hex)
        if self._goal == goal:
            raise ValueError('already bound to this goal')
        self.evidence, self._goal = evidence, goal
        self._parent_gid = None
        self._parent_status = None
        self.problems.clear()

    def odom_gid(self):
        """The single /odom publisher GID, or b'' so that A's start check fails closed."""
        pubs = self._node.get_publishers_info_by_topic(self._node.resolve_topic_name('odom'))
        if len(pubs) != 1:
            return b''
        gid = publisher_gid({'publisher_gid': pubs[0].endpoint_gid})
        return gid if _valid_gid(gid) else b''

    def report(self, *, local_queue_empty):
        if self.evidence is None:
            return dict(no_active_goal=False, no_pending_dispatch=False,
                        reasons=['no bound goal'])
        result = self.evidence.report(self._clock(), local_queue_empty=local_queue_empty)
        if self.problems:
            result['reasons'] = self.problems + result['reasons']
            result['no_active_goal'] = result['no_pending_dispatch'] = False
        return result

    # Jazzy selects a one-argument callback if info has a default value.
    # Require both arguments, then fail closed on missing MessageInfo GIDs.
    def _parent(self, msg, info):
        if self.evidence is None:
            return
        gid = publisher_gid(info)
        if not _valid_gid(gid) or self._parent_gid not in (None, gid):
            self.problems.append('invalid or changed parent publisher')
            return
        self._parent_gid = gid
        for entry in msg.status_list:
            if bytes(entry.goal_info.goal_id.uuid) != self._goal:
                continue
            status = entry.status
            if type(status) is not int or status not in range(1, 7):
                self.problems.append('invalid parent status')
            elif self._parent_status in TERMINAL and status != self._parent_status:
                self.problems.append('terminal parent changed')
            elif status in TERMINAL:
                if self._parent_status is None:
                    self.problems.append('no active parent observed before terminal')
                self.evidence.parent_terminal(self._clock(), publisher_gid=gid)
            self._parent_status = status

    def _child(self, name):
        def record(msg, info):
            if self.evidence is None:
                return
            goals = [(bytes(e.goal_info.goal_id.uuid), e.status) for e in msg.status_list]
            if self._parent_status is None and any(status not in TERMINAL for _, status in goals):
                self.problems.append('child active before bound parent observed')
            self.evidence.children.record(name, publisher_gid(info), goals)
        return record

    def _upstream(self, msg, info):
        if self.evidence is not None:
            t = msg.twist
            self.evidence.upstream(_stamp_ns(msg.header), t.linear.x, t.angular.z, self._clock(),
                                   publisher_gid=publisher_gid(info))
            if any((t.linear.y, t.linear.z, t.angular.x, t.angular.y)):
                self.problems.append('unexpected velocity axes upstream')

    def _downstream(self, name):
        def record(msg, info):
            if self.evidence is not None:
                t = msg.twist
                self.evidence.downstream(name, _stamp_ns(msg.header), t.linear.x, t.angular.z,
                                         self._clock(), publisher_gid=publisher_gid(info))
                if any((t.linear.y, t.linear.z, t.angular.x, t.angular.y)):
                    self.problems.append(f'unexpected velocity axes {name}')
        return record

    def _odom(self, msg, info):
        if self._on_odom is not None:
            gid = publisher_gid(info)
            self._on_odom(msg, gid if _valid_gid(gid) else b'')
