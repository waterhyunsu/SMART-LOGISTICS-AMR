"""No ROS context, discovery, hardware or executor required."""

from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from experiments.imu_drift import ros_node
from experiments.imu_drift.yaw import WHEELS


def sample(ns):
    stamp = NS(sec=10, nanosec=ns)
    imu = NS(
        header=NS(stamp=stamp, frame_id="imu_link"),
        orientation=NS(x=0., y=0., z=0., w=1.),
        angular_velocity=NS(x=0., y=0., z=0.),
        linear_acceleration=NS(x=0., y=0., z=9.81),
        orientation_covariance=[0.] * 9,
        angular_velocity_covariance=[0.] * 9,
        linear_acceleration_covariance=[0.] * 9,
    )
    joint = NS(header=NS(stamp=stamp, frame_id="base_link"), name=list(WHEELS),
               position=[0., 0.], velocity=[0., 0.])
    return imu, joint


def test_exactly_once_and_increasing_in_both_arrival_orders():
    out = []
    pairs = ros_node.ExactPairs(out.append)
    a, b = sample(1)
    c, d = sample(2)
    pairs.on_imu(a)
    pairs.on_imu(a)
    pairs.on_joints(d)
    assert not out
    pairs.on_joints(b)
    assert out == [a] and out[0] is not a
    pairs.on_imu(c)
    for msg in [c, a]:
        pairs.on_imu(msg)
    for msg in [b, d]:
        pairs.on_joints(msg)
    assert out == [a, c]


def test_bad_data_and_duplicate_do_not_republish():
    out = []
    pairs = ros_node.ExactPairs(out.append)
    for ix, ns in enumerate([0, 1_000_000_000, 1, 1, 2]):
        imu, joint = sample(ns)
        if ix == 2:
            joint.position = []
        pairs.on_joints(joint)
        pairs.on_imu(imu)
    assert [msg.header.stamp.nanosec for msg in out] == [0, 2]


def test_disconnect_expires_unmatched_data(monkeypatch):
    out = []
    pairs = ros_node.ExactPairs(out.append)
    clock = Mock(return_value=1.)
    monkeypatch.setattr(ros_node, "monotonic", clock)
    for ns in range(20):
        pairs.on_imu(sample(ns)[0])
    assert len(pairs.imu) == 5 and not out
    clock.return_value = 2.
    pairs.on_joints(sample(19)[1])
    assert not out
    pairs.on_joints(sample(20)[1])
    pairs.on_imu(sample(20)[0])
    assert out == [sample(20)[0]]


@pytest.mark.parametrize("target", ["/imu", "/cmd_vel", "/tf", "/tf_static", "/odom"])
def test_refuses_remapped_output_before_publishing(target):
    node = Mock()
    node.resolve_topic_name.side_effect = lambda t: target if t == ros_node.OUTPUT else t
    with pytest.raises(ValueError):
        ros_node.connect(node)
    node.create_publisher.assert_not_called()


def test_jazzy_wiring_without_ros_context():
    pytest.importorskip("rclpy")
    from rclpy.qos import ReliabilityPolicy
    from sensor_msgs.msg import Imu, JointState

    node = Mock()
    node.resolve_topic_name.side_effect = lambda topic: topic
    ros_node.connect(node)
    node.create_publisher.assert_called_once()
    typ, topic, qos = node.create_publisher.call_args.args
    assert (typ, topic) == (Imu, "/moveit/imu_corrected")
    assert qos.depth == 5 and qos.reliability == ReliabilityPolicy.RELIABLE
    calls = node.create_subscription.call_args_list
    assert [call.args[:2] for call in calls] == [(Imu, "/imu"), (JointState, "/joint_states")]

    assert all(call.args[3].reliability == ReliabilityPolicy.RELIABLE for call in calls)


def test_no_republication_after_gap():
    out = []
    pairs = ros_node.ExactPairs(out.append)
    for ns in (1, 50_000_000, 400_000_000, 450_000_000):
        imu, joint = sample(ns)
        pairs.on_imu(imu)
        pairs.on_joints(joint)
    assert len(out) == 2
    assert pairs.state.fault


def test_both_streams_stalled_with_consecutive_headers(monkeypatch):
    out = []
    pairs = ros_node.ExactPairs(out.append)
    clock = Mock()
    monkeypatch.setattr(ros_node, "monotonic", clock)
    for elapsed, ns in [(0., 0), (1., 50_000_000), (1.01, 100_000_000)]:
        clock.return_value = elapsed
        imu, wheel = sample(ns)
        pairs.on_joints(wheel)
        pairs.on_imu(imu)
    assert len(out) == 1
    assert pairs.state.fault


def test_foreign_pair_does_not_block_earlier_valid_stamps():
    out = []
    pairs = ros_node.ExactPairs(out.append)
    imu, wheel = sample(100)
    imu.header.frame_id = 'foreign'
    imu.header.stamp.sec = 100_000
    pairs.on_imu(imu)
    pairs.on_joints(wheel)
    imu, wheel = sample(200)
    pairs.on_imu(imu)
    pairs.on_joints(wheel)
    assert out == [imu]


def test_live_node_discards_old_and_future_backlog():
    pytest.importorskip("rclpy")
    node = Mock()
    node.resolve_topic_name.side_effect = lambda topic: topic
    node.get_clock().now().nanoseconds = 10_500_000_000
    ros_node.connect(node)
    # Logger cold-start must finish before we have to consume real samples.
    node.get_logger().info.assert_called_once()
    callbacks = [c.args[2] for c in node.create_subscription.call_args_list]
    out = []
    node.create_publisher.return_value.publish.side_effect = out.append
    for ns in (0, 900_000_000, 495_000_000):
        for cb, msg in zip(callbacks, sample(ns)):
            cb(msg)
    assert [m.header.stamp.nanosec for m in out] == [495_000_000]
    node.get_logger().info.assert_called_once()


def test_health_signals_no_input_and_stale_output(monkeypatch):
    pytest.importorskip("rclpy")
    clock = Mock(return_value=0.0)
    monkeypatch.setattr(ros_node, "monotonic", clock)
    node = Mock()
    node.get_clock().now().nanoseconds = 10_000_000_001
    node.resolve_topic_name.side_effect = lambda t: t
    ros_node.connect(node)
    health = node.create_timer.call_args.args[1]
    clock.return_value = 6.0
    health()
    node.get_logger().warning.assert_called_once()
    callbacks = [c.args[2] for c in node.create_subscription.call_args_list]
    for cb, msg in zip(callbacks, sample(1)):
        cb(msg)
    clock.return_value += .4
    health()
    health()
    node.get_logger().error.assert_called_once()
    node.create_publisher.return_value.publish.assert_called_once()


@pytest.mark.parametrize("started", [True, False])
def test_guarded_bringup_exits_on_stall_or_no_sensor(monkeypatch, started):
    pytest.importorskip("rclpy")
    clock = Mock(return_value=0.)
    monkeypatch.setattr(ros_node, "monotonic", clock)
    node = Mock()
    node.get_clock().now().nanoseconds = 10_000_000_001
    node.resolve_topic_name.side_effect = lambda t: t
    node.count_publishers.return_value = 1
    ros_node.connect(node, fail_on_loss=True)
    if started:
        for cb, msg in zip(node.create_subscription.call_args_list, sample(1)):
            cb.args[2](msg)
    clock.return_value = .4 if started else 10.
    with pytest.raises(RuntimeError):
        node.create_timer.call_args.args[1]()


def test_stall_report_preserves_first_gap_and_publish_duration(monkeypatch):
    pytest.importorskip('rclpy')
    clock = Mock(return_value=0.)
    monkeypatch.setattr(ros_node, 'monotonic', clock)
    node = Mock()
    node.resolve_topic_name.side_effect = lambda t: t
    node.get_clock().now().nanoseconds = 10_001_000_000
    ros_node.connect(node)
    health = node.create_timer.call_args.args[1]
    imu, wheel = [c.args[2] for c in node.create_subscription.call_args_list]

    def slow_publish(_):
        clock.return_value = .3

    node.create_publisher.return_value.publish.side_effect = slow_publish
    imu(sample(0)[0])
    wheel(sample(0)[1])
    # Executor resumes with fresh traffic before the delayed health callback.
    imu(sample(300_000_000)[0])
    wheel(sample(300_000_000)[1])
    clock.return_value = .35
    health()
    health()
    node.create_publisher.return_value.publish.assert_called_once()
    node.get_logger().error.assert_called_once()
    report = node.get_logger().error.call_args.args[0]
    for part in ('output_gap_ms=300.0', 'imu_idle_ms=300.0', 'joint_idle_ms=300.0',
                 'publish_ms=300.0', 'max_publish_ms=300.0', 'timer_late_ms=250.0'):
        assert part in report


def test_stall_report_distinguishes_bad_clock_from_missing_sensor(monkeypatch):
    clock = Mock(return_value=0.)
    monkeypatch.setattr(ros_node, 'monotonic', clock)
    now = Mock(return_value=10_001_000_000)
    pairs = ros_node.ExactPairs(Mock(), now)
    pairs.on_imu(sample(0)[0])
    pairs.on_joints(sample(0)[1])
    clock.return_value = .2
    now.return_value = 10_400_000_000
    pairs.on_imu(sample(100_000_000)[0])
    pairs.on_joints(sample(405_000_000)[1])
    assert pairs.expired(.3)
    report = pairs.fault_detail
    for part in ('imu_idle_ms=100.0', 'joint_idle_ms=100.0', 'imu_age_ms=300.0',
                 'joint_age_ms=-5.0', 'imu_stale=1', 'joint_future=1'):
        assert part in report
