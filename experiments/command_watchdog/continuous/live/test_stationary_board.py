"""Opt-in stationary SDK audit on a fresh PTY. Never open a hardware port."""
import os
import subprocess

import pytest

from experiments.command_watchdog.mock_opencr import MockOpenCR


@pytest.mark.parametrize('address', [14, 26, 59, 148, 149, 150, 173])
def test_stationary_interlocks(address, tmp_path):
    binary = os.getenv('MOVEIT_STATIONARY_TEST')
    if not binary:
        pytest.skip('requires isolated stationary_board build')
    env = dict(os.environ, ROS_DOMAIN_ID='117', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_LOG_DIR=str(tmp_path), RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               SKIP_DEFAULT_XML='1')
    for key in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY'):
        env.pop(key, None)
    with MockOpenCR() as board:
        board._memory[address] ^= 1
        result = subprocess.run([binary, board.port], timeout=8, env=env,
                                capture_output=True, text=True)
        assert result.returncode == 3, result.stderr
        expected = ('residual command' if address >= 150 else
                    'stationary precondition' if address in (14, 148) else 'OpenCR interlock')
        assert expected in result.stderr
        assert not board.commands and not board.heartbeats
