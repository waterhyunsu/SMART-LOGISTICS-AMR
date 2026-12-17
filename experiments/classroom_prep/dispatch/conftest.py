"""Keep both classroom ROS tests opt-in and local to a single process."""
import os

import pytest


@pytest.fixture
def isolated_mock():
    if os.getenv('MOVEIT_RUN_AD_MOCK') != '1':
        pytest.skip('Run experiments/classroom_prep/dispatch/run_mock.sh')
    required = {'ROS_DOMAIN_ID': '96', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'OFF',
                'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'SKIP_DEFAULT_XML': '1'}
    forbidden = ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY',
                 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'FASTDDS_ENVIRONMENT_FILE', 'ROS_REMAP_ARGS')
    if any(os.getenv(k) != v for k, v in required.items()) or any(map(os.getenv, forbidden)):
        pytest.fail('Use only the isolated MOCK environment from the guide')
