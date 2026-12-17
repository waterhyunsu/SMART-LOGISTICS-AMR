"""Opt-in Jazzy MOCK of a late TF reader. No shared TF topic or hardware."""
from contextlib import ExitStack
from time import monotonic
from uuid import uuid4


def test_late_static_transform_reader(isolated_mock):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_msgs.msg import TFMessage

    if rclpy.ok():
        pytest.fail('run in a fresh process')
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        ns = '/tf_mock_' + uuid4().hex
        node = rclpy.create_node('probe', namespace=ns, use_global_arguments=False,
                                 enable_rosout=False, start_parameter_services=False)
        stack.callback(node.destroy_node)
        topic = 'tf_static'
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(TFMessage, topic, retained)
        assert publisher.topic_name == f'{ns}/{topic}'
        transform = TransformStamped(child_frame_id='base_scan')
        transform.header.frame_id = 'base_footprint'
        transform.transform.translation.z = 0.12  # synthetic, not a measurement
        transform.transform.rotation.w = 1.0
        sample = TFMessage(transforms=[transform])
        publisher.publish(sample)

        volatile, late = [], []
        node.create_subscription(TFMessage, topic, volatile.append, 1)
        node.create_subscription(TFMessage, topic, late.append, retained)
        deadline = monotonic() + 2
        while monotonic() < deadline and (not late or publisher.get_subscription_count() != 2):
            rclpy.spin_once(node, timeout_sec=0.02)
        rclpy.spin_once(node, timeout_sec=0.05)
        assert publisher.get_subscription_count() == 2
        assert late == [sample]
        assert not volatile
