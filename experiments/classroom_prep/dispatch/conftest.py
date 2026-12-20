"""Keep classroom ROS tests opt-in and local to a single process."""
import os

import pytest


@pytest.fixture
def isolated_mock():
    if os.getenv('MOVEIT_RUN_AD_MOCK') != '1':
        pytest.skip('Run experiments/classroom_prep/dispatch/run_mock.sh')
    from experiments.classroom_prep.dispatch.isolation import require_isolation
    require_isolation()
