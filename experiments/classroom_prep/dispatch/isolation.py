"""Validate the local-only classroom fixture before creating a ROS context."""
import os


def require_isolation():
    required = {'MOVEIT_RUN_AD_MOCK': '1', 'ROS_DOMAIN_ID': '96',
                'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF',
                'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'SKIP_DEFAULT_XML': '1'}
    forbidden = ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY',
                 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'FASTDDS_ENVIRONMENT_FILE', 'ROS_REMAP_ARGS', 'CYCLONEDDS_URI')
    if any(os.getenv(k) != v for k, v in required.items()) or any(map(os.getenv, forbidden)):
        raise RuntimeError('use only the isolated classroom MOCK launcher')
