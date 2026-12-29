"""No device access. Apply the candidate only to a pinned temporary source copy."""

from hashlib import sha256
import os
from pathlib import Path
import subprocess

import pytest


HERE = Path(__file__).resolve().parent
CPP = Path('src/turtlebot3/turtlebot3.cpp')
HEADER = Path('include/turtlebot3/turtlebot3.h')


def pinned(path, digest):
    text = path.read_text(encoding='utf-8')  # Normalize CRLF.
    if sha256(text.encode()).hexdigest() != digest:
        raise ValueError(f'Unexpected OpenCR source: {path.name}')
    return text


def compile_probe(folder, variant):
    binary = folder / variant
    subprocess.run([
        'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
        '-fsanitize=undefined', '-fno-sanitize-recover=all', '-D' + variant,
        '-I', folder, '-I', HERE, HERE / 'probe.cpp', '-o', binary,
    ], check=True)
    return binary


def test_guard_without_external_sources(tmp_path):
    subprocess.run([compile_probe(tmp_path, 'GUARD_ONLY')], timeout=3, check=True)


def upstream(folder, cpp, header, variant):
    # Compile both versions of run() verbatim. Keep just the two relevant cases
    # of the actual write callback. The host supplies decoded control items.
    def section(start, end='\n}'):
        pos = cpp.index(start)
        return cpp[pos:cpp.index(end, pos) + (2 if end == '\n}' else 0)]

    snippets = [
        *header.splitlines()[39:41],
        cpp.splitlines()[106],
        'static bool get_connection_state_with_ros2_node();',
        section('static ControlItemVariables control_items;', '/**'),
        section('static bool connection_state_with_ros2_node = false;', '/**'),
        section('void update_goal_velocity_from_3values(void)\n{'),
        section('static void dxl_slave_write_callback_func(uint16_t item_addr,',
                '    case ADDR_MODEL_INFORM:'),
        section('    case ADDR_CMD_VEL_LINEAR_X:', '    case ADDR_PROFILE_ACC_L:'),
        '  }\n  (void)dxl_err_code;\n}',
        section('void TurtleBot3Core::run()'),
    ]
    (folder / 'upstream.inc').write_text('\n'.join(snippets) + '\n')
    return compile_probe(folder, variant)


@pytest.fixture(scope='module')
def probes(tmp_path_factory):
    if not os.getenv('OPENCR_WAFFLE_SRC'):
        pytest.skip('Set OPENCR_WAFFLE_SRC to the pinned turtlebot3_ros2 library')
    root = Path(os.environ['OPENCR_WAFFLE_SRC'])
    cpp = pinned(root / CPP,
                 '60c2f9eb3fda9fc008970444eaf4de3c9e508cdd596efb5abb9cc1ae346201a1')
    header = pinned(root / HEADER,
                    'fa85d8ee0708cff37722e248c835879df7ff03b83528653495c8e7bf2182a8ca')
    folder = tmp_path_factory.mktemp('board_guard')
    stock = upstream(folder, cpp, header, 'STOCK')
    target = folder / CPP
    target.parent.mkdir(parents=True)
    target.write_text(cpp)
    subprocess.run(['git', 'apply', HERE / 'opencr.patch'], cwd=folder, check=True)
    return stock, upstream(folder, target.read_text(), header, 'CANDIDATE')


def test_stock_retains_goal_at_520ms(probes):
    subprocess.run([probes[0], 'fast'], timeout=3, check=True)


@pytest.mark.parametrize('case', [
    'boot', 'healthy', 'silence', 'heartbeat_only', 'linear_only', 'angular_only',
    'fast', 'late', 'deadline_heartbeat', 'deadline_write', 'late_loop',
    'debug', 'button', 'rc100', 'motor_link', 'failed_delivery', 'active_bus_fault', 'wrap',
])
def test_latched(probes, case):
    # A fresh process resets the static firmware timers for each trace.
    subprocess.run([probes[1], case], timeout=3, check=True)


@pytest.mark.parametrize('phase', range(20))
def test_heartbeat_expiry_at_each_motor_phase(probes, phase):
    subprocess.run([probes[1], 'phase', str(phase)], timeout=3, check=True)
