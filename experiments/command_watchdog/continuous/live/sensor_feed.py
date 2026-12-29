"""One serialized ROS take and its original DDS metadata per local packet."""
import socket


def types():
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
    return {
        '/odom': Odometry, '/battery_state': BatteryState,
        '/moveit/imu_corrected': Imu, '/joint_states': JointState, '/scan': LaserScan,
    }


def receive(channel, kinds, callback):
    from rclpy.serialization import deserialize_message
    try:
        packet, _, flags, _ = channel.recvmsg(16448, 0, socket.MSG_DONTWAIT)
    except BlockingIOError:
        return False
    key, sep, data = packet.partition(b'\0')
    if flags & socket.MSG_TRUNC or not sep or not 24 < len(data) <= 16408:
        raise ValueError('missing or truncated sensor frame')
    topic = key.decode('ascii')
    gid, seq = data[:16], int.from_bytes(data[16:24], 'little')
    if not any(gid) or not 0 < seq < 2**64-1 or topic not in kinds:
        raise ValueError('invalid sensor envelope')
    callback(topic, deserialize_message(data[24:], kinds[topic]), gid, seq)
    return True
