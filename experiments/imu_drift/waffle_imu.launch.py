"""Opt-in, unnamespaced REAL Waffle Pi bringup. Never run alongside bringup."""

import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def with_yaw_correction(driver):
    # Scope this rule to the IMU *subscriber* in the multi-node driver.
    # The turtlebot3_node publisher and the corrector still use raw /imu.
    # Sensor callbacks and odometry share a single driver executor. Keep
    # network sends off its hot path, scoped to this opt-in trial only.
    trial = GroupAction(scoped=True, actions=[
        SetEnvironmentVariable('RMW_FASTRTPS_PUBLICATION_MODE', 'ASYNCHRONOUS'),
        SetEnvironmentVariable('MOVEIT_IMU_TRIAL', '1'),
        ExecuteProcess(
            cmd=[sys.executable, '-B', '-m', 'experiments.imu_drift.ros_node'],
            cwd=str(Path(__file__).resolve().parents[2]), output='screen'),
        GroupAction(actions=[
            SetRemap(src='diff_drive_controller:imu', dst='/moveit/imu_corrected'),
            driver,
        ]),
    ])
    return LaunchDescription([trial])


def generate_launch_description():
    if os.getenv('ROS_DISTRO') != 'jazzy' or os.getenv('TURTLEBOT3_MODEL') != 'waffle_pi':
        raise RuntimeError('Only tested with the Jazzy Waffle Pi driver')
    original = Path(get_package_share_directory('turtlebot3_bringup')) / 'launch' / 'robot.launch.py'
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(original)),
        launch_arguments={'use_sim_time': 'false', 'namespace': ''}.items(),
    )
    return with_yaw_correction(driver)
