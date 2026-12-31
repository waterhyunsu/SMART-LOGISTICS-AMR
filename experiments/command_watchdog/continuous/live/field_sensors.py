"""Opt-in #69 sensor pair. Only field_owner opens OpenCR. CLI is inspection only."""
import argparse
from contextlib import contextmanager, ExitStack, suppress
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
EXTERNAL = peer_nav.FIELD_SENSORS
RELAY_SENSORS = peer_nav.FIELD_RELAY_SENSORS
LIDAR = ('ros2', 'run', 'ld08_driver', 'ld08_driver', '--ros-args',
         '-r', '__node:=ld08_driver', '-p', 'frame_id:=base_scan')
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


def _check_lidar(sys_tty=Path('/sys/class/tty')):
    # This LDS-02 binary selects a CP2102 itself and ignores a port argument.
    port = sys_tty / 'ttyUSB0'
    if list(sys_tty.glob('ttyUSB*')) != [port]:
        raise RuntimeError('expected only ttyUSB0 for LDS-02')
    product = (port / 'device' / '..' / '..' / 'product').read_text()
    if 'CP2102' not in product:
        raise RuntimeError('ttyUSB0 is not the expected LDS-02 bridge')


def _unused(port):
    if port == '/dev/ttyUSB0':
        _check_lidar()
    # fuser sees only accessible processes. The field team must verify the
    # wiring and other users' services before startup. Never detach an owner.
    if not Path(port).is_char_device() or not os.access(port, os.R_OK | os.W_OK):
        raise RuntimeError(f'unavailable serial device {port}')
    result = subprocess.run(['fuser', port], capture_output=True, timeout=2)
    if result.returncode != 1 or result.stdout or result.stderr:
        raise RuntimeError(f'busy or unverifiable serial device {port}')


@contextmanager
def _child(command, *, pass_fds=()):
    process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                               start_new_session=True, pass_fds=pass_fds,
                               env=dict(os.environ, RMW_FASTRTPS_PUBLICATION_MODE='ASYNCHRONOUS'))
    try:
        yield process
        if process.poll() is not None:
            raise RuntimeError(f'sensor exited during session: {command[0]}')
    finally:
        # ros2 run and its LDS driver share a private process group.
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
def sensor_session(node, *, relay=None, inspection_relay=None):
    """Pin the profiled relay or use the local inspection-only band relay."""
    check_env(os.environ)
    if relay is not None and (type(relay) is not tuple or len(relay) != 2
                              or any(type(fd) is not int or fd <= 2 for fd in relay)
                              or relay[0] == relay[1]):
        raise ValueError('expected distinct executable and profile descriptors')
    if inspection_relay is not None and relay is not None:
        raise ValueError('select one relay')
    expected = EXTERNAL if relay is None and inspection_relay is None else RELAY_SENSORS
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as lock:
        lock.bind(b'\0moveit-field-69-sensors')
        _clear(node, expected)
        _unused('/dev/ttyACM0')
        _unused('/dev/ttyUSB0')
        with ExitStack() as stack:
            children = []
            driver = LIDAR
            if expected is RELAY_SENSORS:
                if inspection_relay is not None:
                    exe = stack.enter_context(Path(inspection_relay).open('rb')).fileno()
                    profile_arg, descriptors = '--inspection-bands', (exe,)
                else:
                    exe, profile = relay
                    profile_arg, descriptors = f'/proc/self/fd/{profile}', relay
                command = (f'/proc/self/fd/{exe}', profile_arg, '--exclude-posts',
                           '--ros-args', '-r', '/moveit/body_scan:=/scan')
                children.append(stack.enter_context(_child(command, pass_fds=descriptors)))
                driver += ('-r', '/scan:=/moveit/scan_raw')
            children.append(stack.enter_context(_child(driver)))
            children.append(stack.enter_context(_child(CORRECTOR)))
            # Cold Pi discovery may complete after both child processes report
            # readiness. Only wait while no OpenCR owner or grant exists.
            deadline = time.monotonic() + 8
            waiting = 'publishers'
            while time.monotonic() < deadline:
                _clear(node)
                if any(child.poll() is not None for child in children):
                    raise RuntimeError('sensor exited before startup')
                # Check advertised sources even while the corrector is subscribing.
                gids = peer_nav.pins(node, expected, wait=True)
                waiting = 'publishers' if gids is None else 'IMU subscriptions'
                if (gids is not None and all(node.count_publishers(t) == 1 for t in expected)
                        and all(any(s.node_name == 'moveit_imu_corrector' and s.node_namespace == '/'
                                    for s in node.get_subscriptions_info_by_topic(t))
                                for t in ('/imu', '/joint_states'))):
                    _unused('/dev/ttyACM0')
                    yield {topic: bytes.fromhex(gid) for topic, gid in zip(expected, gids, strict=True)}
                    return
                time.sleep(.02)
            raise TimeoutError(f'sensor discovery incomplete: {waiting}')


def _wait_inspect_peer(node, gids):
    """Wait for discovery only before inspection opens either device."""
    deadline = time.monotonic() + 3.
    while peer_nav.pins(node, peer_nav.NAV, wait=True) is None:
        if time.monotonic() >= deadline:
            raise TimeoutError('missing Nav2 inspection publisher')
        time.sleep(.02)
    peer_nav.peer_arguments(node, gids)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inspect', required=True, metavar='FIELD_OWNER')
    parser.add_argument('--peer', nargs=2, metavar=('CMD_GID', 'STATUS_GID'))
    parser.add_argument('--exclude-posts', action='store_true',
                        help='Inspect only the two front post bands with the sibling post_scan.')
    args = parser.parse_args()
    check_env(os.environ)
    if bool(args.peer) != ('ROS_STATIC_PEERS' in os.environ):
        parser.error('supply --peer only for one configured static peer')
    if args.exclude_posts and (args.peer or 'MOVEIT_INSPECT_PROFILE' in os.environ):
        parser.error('band inspection requires a local session without a geometry profile')
    binary = checked_owner(args.inspect)
    inspection_relay = binary.with_name('post_scan') if args.exclude_posts else None
    os.environ['RMW_FASTRTPS_PUBLICATION_MODE'] = 'ASYNCHRONOUS'
    import rclpy
    from .inspect_feed import Audit, capture, prepare_codecs, summarize
    prepare_codecs()  # Keep cold imports outside the corrector's 5 s startup window.
    rclpy.init(args=[])
    node = rclpy.create_node('moveit_inspect_sensors')
    try:
        time.sleep(.6)  # allow DDS discovery before checking for other owners
        if args.peer:
            _wait_inspect_peer(node, tuple(bytes.fromhex(g) for g in args.peer))
        else:
            _clear(node, peer_nav.NAV)
        if inspection_relay is not None:
            with sensor_session(node, inspection_relay=inspection_relay) as pins:
                _clear(node, peer_nav.NAV)
                subprocess.run([binary, '--inspect'], stdin=subprocess.DEVNULL,
                               check=True, timeout=40)
                _clear(node, peer_nav.NAV)
                current = peer_nav.pins(node, RELAY_SENSORS)
                if current != tuple(gid.hex() for gid in pins.values()):
                    raise RuntimeError('inspection sensor IDs changed')
                print('inspection: /scan=moveit_post_scan /cmd_vel publishers=0 authorized=false')
            return
        audit = Audit()
        with sensor_session(node) as pins:
            capture(binary, *(args.peer or ()), audit=audit)
            if any(audit.gids.get(topic) != gid for topic, gid in pins.items()):
                raise RuntimeError('inspection sensor IDs changed')
        print(summarize(audit, bool(args.peer)))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
