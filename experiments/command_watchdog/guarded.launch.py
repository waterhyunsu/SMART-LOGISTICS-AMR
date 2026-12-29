"""Single Waffle Pi hardware bundle. No fallback to an unguarded driver."""
import hashlib
import json
import os
from pathlib import Path
import sys

from ament_index_python import packages
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, Shutdown,
)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REQUIRED = ('turtlebot3_ros', 'waffle_pi.yaml', 'experiments/imu_drift/ros_node.py',
            'experiments/imu_drift/yaw.py')


def after_ready(driver):
    """Only start once, from this corrector's stdout, after both subscriptions exist."""
    pending = b''
    started = False

    def receive(event):
        nonlocal pending, started
        if started:
            return None
        lines = (pending + event.text).split(b'\n')
        pending = lines.pop()[-64:]
        if any(line.rstrip(b'\r') == b'MOVEIT_IMU_READY' for line in lines):
            started = True
            return [driver]
        return None

    return receive


def build(root, namespace, use_sim_time, usb_port, params):
    if (os.environ.get('TURTLEBOT3_MODEL') != 'waffle_pi' or
            os.environ.get('ROS_DISTRO') != 'jazzy' or os.environ.get('LDS_MODEL') != 'LDS-02'
            or os.environ.get('MOVEIT_IMU_TRIAL') or namespace or use_sim_time.lower() != 'false'
            or usb_port != '/dev/ttyACM0' or params != str(root / 'waffle_pi.yaml')):
        raise RuntimeError('Guarded bringup requires a single Jazzy Waffle Pi with LDS-02 and its pinned parameters')
    hashes = json.loads((root / 'sha256.json').read_text())
    for name in REQUIRED:
        if hashlib.sha256((root / name).read_bytes()).hexdigest() != hashes.get(name):
            raise RuntimeError(f'Guarded bringup bundle mismatch: {name}')

    def include(package, filename, **kwargs):
        path = Path(packages.get_package_share_directory(package)) / 'launch' / filename
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=kwargs.items())

    corrector = ExecuteProcess(
            cmd=[sys.executable, '-B', '-s', '-c',
                 'from experiments.imu_drift.ros_node import main; main(fail_on_loss=True)'],
            cwd=str(root), output='screen')
    driver = Node(executable=str(root / 'turtlebot3_ros'), arguments=['-i', usb_port],
             parameters=[params, {'namespace': '', 'enable_stamped_cmd_vel': True}],
             ros_arguments=['-r', 'diff_drive_controller:imu:=/moveit/imu_corrected'],
             output='screen')
    # Shut down the whole group on any child exit, including a latched sensor fault.
    # Do not arm, respawn or issue a velocity command from launch.
    return [
        RegisterEventHandler(OnProcessExit(on_exit=[
            Shutdown(reason='Guarded bringup component exited')])),
        SetEnvironmentVariable('RMW_FASTRTPS_PUBLICATION_MODE', 'ASYNCHRONOUS'),
        include('turtlebot3_bringup', 'turtlebot3_state_publisher.launch.py',
                namespace='', use_sim_time='false'),
        include('ld08_driver', 'ld08.launch.py', namespace='', port='/dev/ttyUSB0',
                frame_id='base_scan'),
        RegisterEventHandler(OnProcessIO(target_action=corrector, on_stdout=after_ready(driver))),
        corrector,
    ]


def generate_launch_description():
    root = Path(__file__).resolve().parent
    defaults = dict(namespace='', use_sim_time='false', usb_port='/dev/ttyACM0',
                    tb3_param_dir=str(root / 'waffle_pi.yaml'))

    def start(context):
        return build(root, *(LaunchConfiguration(k).perform(context) for k in defaults))

    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        OpaqueFunction(function=start),
    ])
