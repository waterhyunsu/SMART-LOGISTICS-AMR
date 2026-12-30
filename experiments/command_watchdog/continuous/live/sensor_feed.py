"""One serialized ROS take and its original DDS metadata per local packet."""
import socket


GRID = '/moveit/observed_occupancy'
GRID_LIMIT = 128 * 1024
SENSOR_LIMIT = 16 * 1024


def stop_types():
    """F75 stop observer inputs. Odometry already arrives on the sensor feed."""
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import TwistStamped

    actions = ('navigate_to_pose', 'follow_path', 'spin', 'backup', 'drive_on_heading',
               'assisted_teleop', 'wait', 'dock_robot', 'undock_robot')
    return {
        **{f'/{name}/_action/status': GoalStatusArray for name in actions},
        '/cmd_vel_nav': TwistStamped, '/cmd_vel_smoothed': TwistStamped, '/cmd_vel': TwistStamped,
    }


def types(*, f75=False):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
    return {
        '/odom': Odometry, '/battery_state': BatteryState,
        '/moveit/imu_corrected': Imu, '/joint_states': JointState, '/scan': LaserScan,
        '/moveit/visibility_scan': LaserScan,
        '/amcl_pose': PoseWithCovarianceStamped, GRID: OccupancyGrid,
        **(stop_types() if f75 else {}),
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
