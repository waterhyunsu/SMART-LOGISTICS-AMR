"""One serialized ROS take and its original DDS metadata per local packet."""
import socket


GRID = '/moveit/observed_occupancy'
GRID_LIMIT = 128 * 1024
SENSOR_LIMIT = 16 * 1024


def types():
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
    return {
        '/odom': Odometry, '/battery_state': BatteryState,
        '/moveit/imu_corrected': Imu, '/joint_states': JointState, '/scan': LaserScan,
        '/amcl_pose': PoseWithCovarianceStamped, GRID: OccupancyGrid,
    }


def receive(channel, kinds, callback):
    from rclpy.serialization import deserialize_message
    try:
        packet, _, flags, _ = channel.recvmsg(GRID_LIMIT + 64, 0, socket.MSG_DONTWAIT)
    except BlockingIOError:
        return False
    key, sep, data = packet.partition(b'\0')
    if flags & socket.MSG_TRUNC or not sep or len(data) <= 24:
        raise ValueError('missing or truncated sensor frame')
    topic = key.decode('ascii')
    if len(data) - 24 > (GRID_LIMIT if topic == GRID else SENSOR_LIMIT):
        raise ValueError('oversized sensor payload')
    gid, seq = data[:16], int.from_bytes(data[16:24], 'little')
    if not any(gid) or not 0 < seq < 2**64-1 or topic not in kinds:
        raise ValueError('invalid sensor envelope')
    callback(topic, deserialize_message(data[24:], kinds[topic]), gid, seq)
    return True
