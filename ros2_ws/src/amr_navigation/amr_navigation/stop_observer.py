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

from .stop_evidence import StopEvidence, TERMINAL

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
        return bytes(gid) if gid is not None else b''
    except (TypeError, ValueError):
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
        if not isinstance(goal_hex, str) or len(goal_hex) != 32:
            raise ValueError('32-digit hex goal id required')
        self._goal = bytes.fromhex(goal_hex)
        self.evidence = StopEvidence(goal_hex, downstream=tuple(DOWNSTREAM.values()),
                                     **self._limits)

    def odom_gid(self):
        """The single /odom publisher GID, or b'' so that A's start check fails closed."""
        pubs = self._node.get_publishers_info_by_topic(self._node.resolve_topic_name('odom'))
        if len(pubs) != 1:
            return b''
        gid = bytes(pubs[0].endpoint_gid)
        return gid if any(gid) else b''

    def report(self, *, local_queue_empty):
        if self.evidence is None:
            return dict(no_active_goal=False, no_pending_dispatch=False,
                        reasons=['no bound goal'])
        result = self.evidence.report(self._clock(), local_queue_empty=local_queue_empty)
        if self.problems:
            result['reasons'] = self.problems + result['reasons']
            result['no_active_goal'] = result['no_pending_dispatch'] = False
        return result

    # --- callbacks: rclpy passes MessageInfo as the second argument ---
    def _parent(self, msg, info=None):
        if self.evidence is None:
            return
        for entry in msg.status_list:
            if bytes(entry.goal_info.goal_id.uuid) == self._goal and entry.status in TERMINAL:
                self.evidence.parent_terminal(self._clock())

    def _child(self, name):
        def record(msg, info=None):
            if self.evidence is None:
                return
            goals = [(bytes(e.goal_info.goal_id.uuid), int(e.status)) for e in msg.status_list]
            self.evidence.children.record(name, publisher_gid(info), goals)
        return record

    def _upstream(self, msg, info=None):
        if self.evidence is not None:
            t = msg.twist
            self.evidence.upstream(_stamp_ns(msg.header), t.linear.x, t.angular.z, self._clock())
            if any((t.linear.y, t.linear.z, t.angular.x, t.angular.y)):
                self.problems.append('unexpected velocity axes upstream')

    def _downstream(self, name):
        def record(msg, info=None):
            if self.evidence is not None:
                t = msg.twist
                self.evidence.downstream(name, _stamp_ns(msg.header), t.linear.x, t.angular.z,
                                         self._clock())
        return record

    def _odom(self, msg, info=None):
        if self._on_odom is not None:
            self._on_odom(msg, publisher_gid(info))
