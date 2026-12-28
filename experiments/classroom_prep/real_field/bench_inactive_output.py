"""Jazzy BENCH: compare inactive velocity endpoints, without an actuator or goal."""
import os
from pathlib import Path
import secrets
import signal
import subprocess
import time


def verify(*, routed=False):
    if (os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or
            os.getenv('ROS_DISTRO') != 'jazzy' or not os.getenv('ROS_DOMAIN_ID') or
            any(os.getenv(k) for k in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                                       'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_NAMESPACE'))):
        raise RuntimeError('use a dedicated localhost Jazzy process')
    import rclpy
    import yaml
    import tempfile
    from lifecycle_msgs.srv import ChangeState, GetState
    from lifecycle_msgs.msg import Transition, State
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    rclpy.init(args=[])
    ns = '/check_' + secrets.token_hex(10)
    node = rclpy.create_node('observer', namespace=ns)
    children = []
    temp = tempfile.TemporaryDirectory()
    root = Path(get_package_share_directory('nav2_bringup'))
    params = yaml.safe_load((root/'params/nav2_params.yaml').read_text())
    config = Path(temp.name)/'inactive.yaml'
    config.write_text(yaml.safe_dump({ns[1:]: params}))

    def call(name, service, kind, req):
        cli = node.create_client(kind, name+'/'+service)
        try:
            if not cli.wait_for_service(timeout_sec=6.):
                raise RuntimeError(name+' service missing')
            future = cli.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=8.)
            if not future.done():
                raise RuntimeError(name+' lifecycle timeout')
            return future.result()
        finally:
            node.destroy_client(cli)

    def start(pkg, exe, name, *remap):
        args = [str(Path(get_package_prefix(pkg))/'lib'/pkg/exe), '--ros-args',
                '--params-file', str(config), '-r', '__ns:='+ns, '-r', '__node:='+name,
                '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
                '-p', 'enable_stamped_cmd_vel:=true', '--log-level', 'warn', *remap]
        children.append(subprocess.Popen(args, stdin=subprocess.DEVNULL))
        req = ChangeState.Request()
        req.transition.id = Transition.TRANSITION_CONFIGURE
        if not call(name, 'change_state', ChangeState, req).success:
            raise RuntimeError('configuration failed: '+name)
        state = call(name, 'get_state', GetState, GetState.Request()).current_state
        if state.id != State.PRIMARY_STATE_INACTIVE:
            raise RuntimeError('expected inactive '+name)

    def check(topic, expected, *, readers=False):
        lookup = node.get_subscriptions_info_by_topic if readers else node.get_publishers_info_by_topic
        until = time.monotonic()+3
        while True:
            eps = lookup(ns+'/'+topic)
            if sorted(e.node_name for e in eps) == sorted(expected):
                break
            if time.monotonic() >= until:
                raise RuntimeError((topic, [e.node_name for e in eps], expected))
            time.sleep(.03)
        if any(e.node_namespace != ns or e.topic_type != 'geometry_msgs/msg/TwistStamped'
               for e in eps):
            raise RuntimeError('wrong name or velocity type')
        print(topic, 'readers' if readers else 'writers', expected, flush=True)

    try:
        start('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
              '-r', 'cmd_vel:=cmd_vel_nav')
        start('nav2_collision_monitor', 'collision_monitor', 'collision_monitor')
        check('cmd_vel_nav', ['velocity_smoother'], readers=True)
        check('cmd_vel_smoothed', ['velocity_smoother'])
        check('cmd_vel_smoothed', ['collision_monitor'], readers=True)
        check('cmd_vel', ['collision_monitor'])
        route = ('-r', 'cmd_vel:=cmd_vel_nav') if routed else ()
        start('opennav_docking', 'opennav_docking', 'docking_server', *route)
        if routed:
            check('cmd_vel_nav', ['docking_server'])
            check('cmd_vel', ['collision_monitor'])
        else:
            check('cmd_vel', ['collision_monitor', 'docking_server'])
        if any(p.poll() is not None for p in children):
            raise RuntimeError('node stopped')
        print('routed docking' if routed else 'duplicate route reproduced',
              'no activation, no goal, no motor')
    finally:
        for p in reversed(children):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in children:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        node.destroy_node()
        rclpy.try_shutdown()
        temp.cleanup()
        if any(p.returncode for p in children):
            raise RuntimeError('node shutdown: '+str([p.returncode for p in children]))


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--route-docking', action='store_true')
    verify(routed=parser.parse_args().route_docking)
