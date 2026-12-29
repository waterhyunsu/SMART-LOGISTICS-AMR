"""Compile selected upstream Waffle ROS 2 functions on the host, with no I/O."""
from hashlib import sha256
import os
from pathlib import Path
import subprocess

import pytest


def lines(path, digest):
    # Line ranges below refer only to ROBOTIS-GIT/OpenCR 68ec75d. No downloads.
    text = path.read_text(encoding='utf-8')
    if sha256(text.encode()).hexdigest() != digest:
        raise ValueError(f'Unexpected upstream source: {path.name}')
    return [''] + text.splitlines()  # 1-based


@pytest.fixture(scope='module')
def probe(tmp_path_factory):
    if not os.getenv('OPENCR_WAFFLE_SRC'):
        pytest.skip('Set OPENCR_WAFFLE_SRC to the pinned turtlebot3_ros2 library')
    root = Path(os.environ['OPENCR_WAFFLE_SRC'])
    cpp = lines(root / 'src/turtlebot3/turtlebot3.cpp',
                '60c2f9eb3fda9fc008970444eaf4de3c9e508cdd596efb5abb9cc1ae346201a1')
    header = lines(root / 'include/turtlebot3/turtlebot3.h',
                   'fa85d8ee0708cff37722e248c835879df7ff03b83528653495c8e7bf2182a8ca')
    folder = tmp_path_factory.mktemp('waffle')
    # Unmodified timeout, mixer and motor block. The packet callback is modeled
    # by supplying its decoded command directly, after connection processing.
    source = [header[40], cpp[107], *cpp[931:969], *cpp[633:640],
              'void motor_tick() {', cpp[576], *cpp[615:626], '}']
    (folder / 'upstream.inc').write_text('\n'.join(source) + '\n')
    binary = folder / 'probe'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-I', folder, Path(__file__).with_name('waffle_probe.cpp'),
                    '-o', binary], check=True)
    return binary


@pytest.mark.parametrize('case', [
    'silence', 'repeat', 'heartbeat_only', 'debug', 'button', 'bus_loss',
    'early_reconnect', 'late_reconnect', 'skip_540', 'blocked_loop',
    'initial_transition',
])
def test_upstream_decisions(probe, case):
    # Fresh process resets the upstream static timers each time.
    run = subprocess.run([probe, case], timeout=3)
    if case == 'late_reconnect' and run.returncode == 54:
        pytest.fail('NO_FRESH_ZERO_AT_540')
    assert run.returncode == 0
