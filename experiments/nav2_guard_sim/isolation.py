"""Fail closed before starting the simulation or creating ROS endpoints."""
import os
from uuid import UUID


def require_isolation():
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain.isascii() or not domain.isdecimal() or not 60 <= int(domain) <= 79:
        raise ValueError('Select a dedicated local simulation domain from 60 to 79')
    if (os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or os.environ.get('SKIP_DEFAULT_XML') != '1'
            or os.environ.get('GZ_IP') != '127.0.0.1'
            or any(os.environ.get(k) for k in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                                               'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                               'FASTDDS_DEFAULT_PROFILES_FILE', 'GZ_RELAY'))):
        raise ValueError('Use a dedicated local Fast DDS and Gazebo environment')
    key = os.environ.get('GZ_PARTITION', '')
    if key != 'guard_sim_' + UUID(key.removeprefix('guard_sim_')).hex:
        raise ValueError('Expected a unique Gazebo trial partition')
