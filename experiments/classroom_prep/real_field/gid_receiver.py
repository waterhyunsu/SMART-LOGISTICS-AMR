"""Feed the *same* serialized sample and DDS publisher identity to Python.

Local BENCH only. The C++ peer receives synthetic odometry, statuses and velocities.
There is no pairing by timestamp, ROS relay or inferred publisher identity.
"""
import socket


class PublisherError(RuntimeError):
    pass


class ObserverNode:
    """Register D's own callbacks on synthetic wires instead of ROS commands."""

    KEYS = {
        'odom': 'o', 'cmd_vel_nav': 'u', 'cmd_vel_smoothed': 's', 'cmd_vel': 'f',
        'navigate_to_pose/_action/status': 'p',
        **{name + '/_action/status': str(i) for i, name in enumerate((
            'follow_path', 'spin', 'backup', 'drive_on_heading',
            'assisted_teleop', 'wait', 'dock_robot', 'undock_robot'))},
    }

    def __init__(self, node):
        self._node = node
        self.channels = {}

    def resolve_topic_name(self, topic):
        return self._node.resolve_topic_name('sample_' + self.KEYS[topic])

    def get_publishers_info_by_topic(self, topic):
        return self._node.get_publishers_info_by_topic(topic)

    def create_subscription(self, kind, topic, callback, qos):
        key = self.KEYS[topic].encode()
        if key in self.channels:
            raise PublisherError('duplicate observer subscription')
        msg_type = kind.__module__.split('.')[0] + '/msg/' + kind.__name__
        self.channels[key] = self.resolve_topic_name(topic), msg_type, callback

    def connect(self, fault):
        if len(self.channels) != len(self.KEYS):
            raise PublisherError('missing observer subscription')
        return Receiver(self._node, self.channels, fault)


def _owner(pubs, namespace, topic_type):
    if len(pubs) != 1:
        raise PublisherError('expected a single publisher')
    pub = pubs[0]
    try:
        gid = bytes(pub.endpoint_gid)
    except (AttributeError, TypeError, ValueError) as exc:
        raise PublisherError('unreadable publisher identity') from exc
    if (pub.node_name != 'fixture' or pub.node_namespace != namespace or
            pub.topic_type != topic_type or len(gid) != 16 or not any(gid)):
        raise PublisherError('unknown publisher')
    return gid


class Receiver:
    """Single executor. An invalid sample or transport failure ends this binding."""

    def __init__(self, node, channels, fault):
        self._node = node
        self._channels = dict(channels)
        self._fault = fault
        self._failed = False
        self._pinned = self._graph()

    def owner(self, key):
        return self._pinned[key]

    def _graph(self):
        node = self._node
        identities = {
            key: _owner(node.get_publishers_info_by_topic(topic),
                        node.get_namespace(), kind)
            for key, (topic, kind, _) in self._channels.items()
        }
        if len(set(identities.values())) != len(identities):
            raise PublisherError('ambiguous publisher identities')
        return identities

    def receive(self, stream):
        """Deliver one complete packet from the private SOCK_SEQPACKET peer."""
        if self._failed:
            raise PublisherError('receiver failed')
        try:
            frame, _, flags, _ = stream.recvmsg(17 + 8192)
            channel = frame[:1]
            if flags & socket.MSG_TRUNC or len(frame) <= 17 or channel not in self._channels:
                raise PublisherError('missing or invalid frame')
            gid = frame[1:17]
            if not any(gid):
                raise PublisherError('missing sample GID')
            if gid != self._pinned[channel] or self._graph() != self._pinned:
                raise PublisherError('publisher changed')

            from rclpy.serialization import deserialize_message
            from rosidl_runtime_py.utilities import get_message
            _, kind, callback = self._channels[channel]
            msg = deserialize_message(frame[17:], get_message(kind))
            callback(msg, {'publisher_gid': gid})
            return channel, msg, gid
        except Exception:
            self._failed = True
            self._fault()
            raise
