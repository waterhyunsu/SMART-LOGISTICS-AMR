"""Route #69's original F75 DDS samples to D's stop observer, without ROS relays."""
from .direct_inputs import direct_frame_reader
from .peer_nav import CMD, STATUS


_FOLLOW = '/follow_path/_action/status'
_DOCK = ('/dock_robot/_action/status', '/undock_robot/_action/status')


def _stop_publishers(node, topics, *, attached=False):
    """Check D's docking-excluded graph before subscription, binding and release."""
    from amr_navigation.velocity_graph import STAMPED, TOPICS, evaluate

    pins, graph, writers = {}, {}, {}
    for topic in topics:
        pubs = node.get_publishers_info_by_topic(topic)
        if topic in TOPICS:
            subs = node.get_subscriptions_info_by_topic(topic)
            if any(s.node_namespace != '/' or s.topic_type != STAMPED for s in subs):
                raise ValueError('unexpected velocity subscriber')
            readers = [(s.node_name, s.topic_type) for s in subs]
            # D requires the smoother as the only upstream consumer before
            # the F75 read-only tap attaches. Discount only that one tap.
            tap = ('moveit_field_owner', STAMPED)
            if attached and topic == '/cmd_vel_nav' and tap in readers:
                readers.remove(tap)
            graph[topic] = dict(pubs=[(p.node_name, p.topic_type) for p in pubs], subs=readers)
        elif topic in _DOCK:
            if pubs:
                raise ValueError('unexpected docking status')
            continue
        elif not pubs and topic not in (STATUS, _FOLLOW):
            continue  # Only configured behavior plugins expose status endpoints.
        for pub in pubs:
            gid = bytes(pub.endpoint_gid)
            if (pub.node_namespace != '/' or len(gid) != 16 or not any(gid) or gid in writers):
                raise ValueError('invalid stop input identity')
            writers[gid] = (topic, pub.node_name)
            if topic not in TOPICS:
                owner = {STATUS: 'bt_navigator', _FOLLOW: 'controller_server'}.get(
                    topic, 'behavior_server')
                if pub.node_name != owner or pub.topic_type != 'action_msgs/msg/GoalStatusArray':
                    raise ValueError('unexpected action status publisher')
            # Behavior plugins may advertise upstream. Their commands cannot
            # be evidence that the FollowPath controller has stopped.
            if topic == '/cmd_vel_nav' and pub.node_name == 'behavior_server':
                continue
            if topic in pins:
                raise ValueError('ambiguous stop input')
            pins[topic] = gid
        if topic not in pins:
            raise ValueError('missing stop input')
    if not evaluate(graph, node.get_node_names(), 'exclude')['ok']:
        raise ValueError('unexpected F75 velocity graph')
    return pins, writers


class NativeStopReader:
    """One owner, one set of subscriptions, one reserved goal per leg.

    Register the observer's public subscription API locally. The actual takes
    happen in field_owner, including the message-specific publisher GID that
    older Jazzy rclpy builds omit. The discovery graph only vetoes a source.
    """

    def __init__(self, node, peer_gids, read_supervision, *, decel_lin, decel_ang, frequency):
        from amr_navigation.stop_observer import Nav2StopObserver
        from experiments.command_watchdog.continuous.live.sensor_feed import stop_types

        self.node = node
        self.peers = peer_gids
        cmd, parent = peer_gids
        if (type(peer_gids) is not tuple or cmd == parent or
                not all(type(g) is bytes and len(g) == 16 and any(g) for g in peer_gids)):
            raise ValueError('expected the two F75 peer identities')
        self._last = {}
        self.types = stop_types()
        self._pins, self._writers = _stop_publishers(node, self.types)
        if self._pins[CMD] != cmd or self._pins[STATUS] != parent:
            raise ValueError('different F75 peer identities')
        self._bound = self._finished = False
        self._callbacks = {}
        self.observer = Nav2StopObserver(self, decel_lin=decel_lin, decel_ang=decel_ang,
                                         frequency=frequency)
        if self._callbacks.keys() != self.types.keys():
            raise ValueError('incomplete native stop observation')
        self.supervisor = read_supervision
        self._read = direct_frame_reader(read_supervision, stop_observer=self.observer)

    def resolve_topic_name(self, topic):
        return self.node.resolve_topic_name(topic)

    def get_publishers_info_by_topic(self, topic):
        return self.node.get_publishers_info_by_topic(topic)

    def create_subscription(self, kind, topic, callback, qos):
        name = '/' + topic
        if self.resolve_topic_name(topic) != name:
            raise ValueError('remapped stop observer')
        if name == '/odom':
            # No on_odom callback. A already consumes the original wheel pair.
            return
        if kind is not self.types.get(name) or name in self._callbacks:
            raise ValueError('unexpected stop observer input')
        self._callbacks[name] = callback

    def receive(self, topic, msg, gid, seq):
        if (type(msg) is not self.types.get(topic)
                or type(gid) is not bytes or len(gid) != 16 or not any(gid)
                or type(seq) is not int or not 0 < seq < 2**64-1
                or self._pins.get(topic) != gid
                or (topic in self._last and seq != self._last[topic]+1)):
            raise ValueError('missing, repeated or conflicting stop input')
        self._last[topic] = seq
        from .onboard_supervision import OnboardSupervisor
        if type(self.supervisor) is OnboardSupervisor:
            self.supervisor.actions.receive(topic, msg)
        self._callbacks[topic](msg, {'publisher_gid': gid})

    def __call__(self, context, *, sensors, dispatch):
        obs, replan = self._read(context, sensors=sensors, dispatch=dispatch)
        binding = context[0] is not None and not self._bound
        finished = dispatch.goal_id is not None and not dispatch.outstanding and obs.idle()
        if binding or (finished and not self._finished):
            current = _stop_publishers(self.node, self.types, attached=True)
            if current != (self._pins, self._writers):
                raise ValueError('stop input publisher changed')
            self._bound = True
            self._finished = finished
        return obs, replan
