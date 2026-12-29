"""Opt-in #69 sensor pair. Only field_owner opens OpenCR. CLI is inspection only."""
import argparse
from contextlib import contextmanager, suppress
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from experiments.classroom_prep.real_field import peer_nav


ROOT = Path(__file__).resolve().parents[4]
BOARD = ('/imu', '/joint_states', '/battery_state', '/odom')
EXTERNAL = {'/scan': (None, 'sensor_msgs/msg/LaserScan'),
            '/moveit/imu_corrected': ('moveit_imu_corrector', 'sensor_msgs/msg/Imu')}
LIDAR = ('ros2', 'launch', 'ld08_driver', 'ld08.launch.py',
         'port:=/dev/ttyUSB0', 'frame_id:=base_scan')
CORRECTOR = (sys.executable, '-B', '-s', '-c',
             'from experiments.imu_drift.ros_node import main; main(fail_on_loss=True)')


def checked_owner(executable):
    """Query only the compile-time marker, before any ROS or SDK startup."""
    path = Path(executable).resolve(strict=True)
    if (path.name != 'field_owner' or not path.is_file()
            or path.stat().st_mode & 0o022 or path.stat().st_uid != os.geteuid()):
        raise ValueError('expected a private field_owner build')
    info = subprocess.run([path, '--build-info'], check=True, timeout=5,
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)
    if info.stdout != b'field_owner MOVEIT_MOTOR_TIMER\n':
        raise ValueError('expected motor timer field_owner')
    return path


def check_env(env):
    if (env.get('TURTLEBOT3_MODEL') != 'waffle_pi' or env.get('LDS_MODEL') != 'LDS-02'
            or any(k in env for k in ('MOVEIT_FIELD_PTY', 'MOVEIT_OFFLINE_REPLAY',
                                      'MOVEIT_IMU_TRIAL'))):
        raise ValueError('expected the Waffle Pi and LDS-02 without replay or trial overrides')
    if 'ROS_STATIC_PEERS' in env:
        peer_nav.check_env(env)
        return
    domain = env.get('ROS_DOMAIN_ID', '')
    if (env.get('ROS_DISTRO') != 'jazzy' or env.get('SKIP_DEFAULT_XML') != '1'
            or env.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not (domain.isascii() and domain.isdecimal() and len(domain) <= 3
                    and 0 < int(domain) <= 232)
            or any(k in env for k in ('ROS_NAMESPACE', 'ROS_LOCALHOST_ONLY',
                                      'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                      'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE'))):
        raise ValueError('expected an isolated nondefault Jazzy Fast DDS domain')


def _unused(port):
    # fuser sees only accessible processes. The field team must verify the
    # wiring and other users' services before startup. Never detach an owner.
    if not Path(port).is_char_device() or not os.access(port, os.R_OK | os.W_OK):
        raise RuntimeError(f'unavailable serial device {port}')
    result = subprocess.run(['fuser', port], capture_output=True, timeout=2)
    if result.returncode != 1 or result.stdout or result.stderr:
        raise RuntimeError(f'busy or unverifiable serial device {port}')


@contextmanager
def _child(command):
    process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                               start_new_session=True,
                               env=dict(os.environ, RMW_FASTRTPS_PUBLICATION_MODE='ASYNCHRONOUS'))
    try:
        yield process
        if process.poll() is not None:
            raise RuntimeError(f'sensor exited during session: {command[0]}')
    finally:
        # ros2 launch and its LDS driver share a private process group.
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise


def _clear(node, extra=()):
    if (node.get_parameter('use_sim_time').value is not False
            or node.get_clock().ros_time_is_active
            or any(node.count_publishers(t) for t in ('/clock', *BOARD, *extra))):
        raise RuntimeError('simulated time or existing sensor/board publisher')


@contextmanager
def sensor_session(node):
    """Start one pair per leg. Observed GIDs still require trusted field attribution."""
    check_env(os.environ)
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as lock:
        lock.bind(b'\0moveit-field-69-sensors')
        _clear(node, EXTERNAL)
        _unused('/dev/ttyACM0')
        _unused('/dev/ttyUSB0')
        with _child(LIDAR) as lidar, _child(CORRECTOR) as imu:
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                _clear(node)
                if lidar.poll() is not None or imu.poll() is not None:
                    raise RuntimeError('sensor exited before startup')
                # The corrector advertises before it installs both subscriptions.
                if (all(node.count_publishers(t) for t in EXTERNAL)
                        and all(any(s.node_name == 'moveit_imu_corrector' and s.node_namespace == '/'
                                    for s in node.get_subscriptions_info_by_topic(t))
                                for t in ('/imu', '/joint_states'))):
                    gids = peer_nav.pins(node, EXTERNAL)
                    _unused('/dev/ttyACM0')
                    yield {topic: bytes.fromhex(gid) for topic, gid in zip(EXTERNAL, gids)}
                    return
                time.sleep(.02)
            raise TimeoutError('no LDS-02 or driving IMU corrector')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inspect', required=True, metavar='FIELD_OWNER')
    parser.add_argument('--peer', nargs=2, metavar=('CMD_GID', 'STATUS_GID'))
    args = parser.parse_args()
    check_env(os.environ)
    if bool(args.peer) != ('ROS_STATIC_PEERS' in os.environ):
        parser.error('supply --peer only for one configured static peer')
    binary = checked_owner(args.inspect)
    os.environ['RMW_FASTRTPS_PUBLICATION_MODE'] = 'ASYNCHRONOUS'
    import rclpy
    from .inspect_feed import Audit, inspect, prepare_codecs
    prepare_codecs()  # Keep cold imports outside the corrector's 5 s startup window.
    rclpy.init(args=[])
    node = rclpy.create_node('moveit_inspect_sensors')
    try:
        time.sleep(.6)  # allow DDS discovery before checking for other owners
        if args.peer:
            peer_nav.peer_arguments(node, tuple(bytes.fromhex(g) for g in args.peer))
        else:
            _clear(node, peer_nav.NAV)
        audit = Audit()
        with sensor_session(node) as pins:
            result = inspect(binary, *(args.peer or ()), audit=audit)
            if any(audit.gids.get(topic) != gid for topic, gid in pins.items()):
                raise RuntimeError('inspection sensor IDs changed')
        print(result)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
