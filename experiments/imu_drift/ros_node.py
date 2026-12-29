"""Exact-stamp IMU correction sidecar. No controller, odometry or TF output."""

from collections import Counter, deque
from time import monotonic

from .yaw import StationaryYaw, correct_imu, stamp_ns


IMU = "/imu"
JOINTS = "/joint_states"
OUTPUT = "/moveit/imu_corrected"
DEPTH = 5
MAX_WAIT_S = 0.25
HEALTH_S = 0.1


class ExactPairs:
    """Bounded, single-threaded matcher. Consume each stamp at most once."""

    def __init__(self, publish, now_ns=None):
        self.state = StationaryYaw()
        self.publish = publish
        self.now_ns = now_ns
        self.last_output = None
        self.rejected = deque(maxlen=DEPTH)
        self.imu = {}
        self.joints = {}
        self.consumed = -1
        self.last_rx = {}
        self.age_ms = {}
        self.drops = Counter()
        self.publish_s = self.max_publish_s = 0.
        self.fault_detail = ''

    def on_imu(self, msg):
        self._receive(msg, self.imu)

    def on_joints(self, msg):
        self._receive(msg, self.joints)

    def _receive(self, msg, queue):
        now = monotonic()
        if self.state.fault or self.expired(now):
            return
        source = 'imu' if queue is self.imu else 'joint'
        self.last_rx[source] = now
        try:
            key = stamp_ns(msg)
        except (ValueError, AttributeError, TypeError):
            self.drops[source + '_bad_stamp'] += 1
            self.age_ms.pop(source, None)
            return
        age_ns = self.now_ns() - key if self.now_ns is not None else None
        if age_ns is not None:
            self.age_ms[source] = age_ns / 1e6
        if key <= self.consumed or key in queue or key in self.rejected:
            self.drops[source + '_repeat_or_old'] += 1
            return
        if age_ns is not None and not 0 <= age_ns <= MAX_WAIT_S * 1e9:
            self.drops[source + ('_future' if age_ns < 0 else '_stale')] += 1
            return
        queue[key] = (now, msg)
        if len(queue) > DEPTH:
            del queue[min(queue)]
            self.drops[source + '_evicted'] += 1
        if key not in self.imu or key not in self.joints:
            return

        # An invalid future stamp must not advance the accepted watermark.
        imu_time, imu = self.imu.pop(key)
        joint_time, joint = self.joints.pop(key)
        if abs(imu_time - joint_time) > MAX_WAIT_S:
            self.drops['pair_timeout'] += 1
            self.rejected.append(key)
            return
        try:
            corrected = correct_imu(self.state, imu, joint)
        except ValueError:
            self.drops['invalid_pair'] += 1
            if self.state.fault:
                self._snapshot(now)
            self.rejected.append(key)
            return
        self.consumed = key
        before = monotonic()
        self.publish(corrected)
        self.publish_s = monotonic() - before
        self.max_publish_s = max(self.publish_s, self.max_publish_s)
        self.last_output = now

    def _snapshot(self, now):
        # Freeze evidence at the first fault, before any arriving backlog.
        fields = [f'publish_ms={self.publish_s * 1000:.1f}',
                  f'max_publish_ms={self.max_publish_s * 1000:.1f}']
        if self.last_output is not None:
            fields.append(f'output_gap_ms={(now - self.last_output) * 1000:.1f}')
        for source, last in self.last_rx.items():
            fields.append(f'{source}_idle_ms={(now - last) * 1000:.1f}')
            if source in self.age_ms:
                fields.append(f'{source}_age_ms={self.age_ms[source]:.1f}')
        fields.extend(f'{reason}={count}' for reason, count in self.drops.items())
        self.fault_detail = ' '.join(fields)

    def expired(self, now):
        # Also check in the callback: a stalled executor can delay the timer.
        if self.last_output is None or now - self.last_output <= MAX_WAIT_S:
            return False
        if not self.state.fault:
            self._snapshot(now)
            self.state.fault = 'Corrected IMU interrupted: start a new stationary session'
            self.state.still = False
        return True


def connect(node, *, fail_on_loss=False, parked_probe=False, travel_probe=False):
    """Validate resolved topics before creating any sensor publisher."""
    if parked_probe and (not fail_on_loss or node.get_name() != 'moveit_parked_bias_probe'):
        raise ValueError('stationary inspection only')
    if travel_probe and (parked_probe or not fail_on_loss or
                         node.get_name() != 'moveit_travel_bias_trial'):
        raise ValueError('separate travel trial required')
    for topic in (IMU, JOINTS, OUTPUT):
        if node.resolve_topic_name(topic) != topic:
            raise ValueError(f"Topic remapping is disabled for {topic}")

    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, JointState

    qos = QoSProfile(depth=DEPTH, reliability=ReliabilityPolicy.RELIABLE)
    publisher = node.create_publisher(Imu, OUTPUT, qos)
    warned = False
    started = monotonic()
    last_health = started

    # A cold rclpy logger can block for several acquisition periods on the Pi.
    # Keep that work out of the first wheel/IMU callback.
    node.get_logger().info('Waiting for matched wheel and IMU samples')

    def emit(message):
        nonlocal warned
        if travel_probe and pairs.state.rate is None:
            return  # No uncalibrated pose increments during startup.
        publisher.publish(message)
        warned = False

    pairs = ExactPairs(emit, lambda: node.get_clock().now().nanoseconds)
    if parked_probe:
        from .parked_bias import ParkedBias
        pairs.state = ParkedBias()
    if travel_probe:
        from .travel_bias import TravelBias
        pairs.state = TravelBias()

    def health():
        nonlocal warned, last_health
        now = monotonic()
        late_ms = max(0., now - last_health - HEALTH_S) * 1000
        last_health = now
        if fail_on_loss and any(node.count_publishers(t) > 1 for t in (IMU, JOINTS, OUTPUT)):
            raise RuntimeError('Duplicate sensor source in guarded bringup')
        if pairs.expired(now) or pairs.state.fault:
            if not warned:
                node.get_logger().error(
                    f'{pairs.state.fault} {pairs.fault_detail} timer_late_ms={late_ms:.1f}')
                warned = True
            if fail_on_loss:
                raise RuntimeError(pairs.state.fault)
            return
        if pairs.last_output is None:
            if fail_on_loss and now - started > 5.0:
                raise RuntimeError('No matching IMU and wheel samples at startup')
            if not warned and monotonic() - started > 5.0:
                node.get_logger().warning('Waiting for matching Waffle Pi IMU and wheel samples')
                warned = True

    # Stock Jazzy Waffle Pi publishes both streams as RELIABLE.
    node.create_subscription(Imu, IMU, pairs.on_imu, qos)
    node.create_subscription(JointState, JOINTS, pairs.on_joints, qos)
    node.create_timer(HEALTH_S, health)


def main(args=None, *, fail_on_loss=False, travel_probe=False):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = rclpy.create_node(
        "moveit_travel_bias_trial" if travel_probe else "moveit_imu_corrector",
        enable_rosout=False, start_parameter_services=False
    )
    try:
        connect(node, fail_on_loss=fail_on_loss, travel_probe=travel_probe)
        if fail_on_loss:
            print('MOVEIT_IMU_READY', flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
