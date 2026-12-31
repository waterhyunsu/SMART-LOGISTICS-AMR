"""No device access. Apply the candidate only to a pinned temporary source copy."""

from hashlib import sha256
import os
from pathlib import Path
import shutil
import subprocess

import pytest


HERE = Path(__file__).resolve().parent
CPP = Path('src/turtlebot3/turtlebot3.cpp')
HEADER = Path('include/turtlebot3/turtlebot3.h')
MOTOR_CPP = CPP.with_name('turtlebot3_motor_driver.cpp')
MOTOR_HEADER = HEADER.with_name('turtlebot3_motor_driver.h')


def pinned(path, digest):
    text = path.read_text(encoding='utf-8')  # Normalize CRLF.
    if sha256(text.encode()).hexdigest() != digest:
        raise ValueError(f'Unexpected OpenCR source: {path.name}')
    return text


def compile_probe(folder, variant):
    binary = folder / variant
    flags = ['-std=c++17', '-DCANDIDATE'] if variant == 'HOST69' else ['-std=c++11']
    if (folder / 'motor_decl.inc').exists():
        flags.append('-DPINNED_MOTOR')
    if variant == 'TRIAL69':
        flags = ['-std=c++17', '-DCANDIDATE', '-DHOST69', '-DMOVEIT_BUS_TRIAL']
    if variant == 'TIMER69':
        flags = ['-std=c++17', '-DCANDIDATE', '-DHOST69', '-DMOVEIT_BUS_TRIAL',
                 '-DMOVEIT_MOTOR_TIMER']
    if variant == 'TIMER_PROBE':
        flags.extend(['-DCANDIDATE', '-DMOVEIT_MOTOR_TIMER', '-DMOVEIT_BUS_TRIAL'])
    if variant == 'BUTTON_TRIAL':
        flags.append('-DMOVEIT_BUTTON_TRIAL')
    if variant in ('BUS_TRIAL', 'BUTTON_TRIAL'):
        flags.extend(['-DCANDIDATE', '-DMOVEIT_BUS_TRIAL'])
    if variant == 'UNWIRED':
        flags.append('-DCANDIDATE')
    subprocess.run([
        'g++', *flags, '-Wall', '-Wextra', '-Werror', '-pedantic',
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
        next(line for line in cpp.splitlines() if 'const uint32_t HEARTBEAT_TIMEOUT_MS' in line),
        'static bool get_connection_state_with_ros2_node();',
        section('static ControlItemVariables control_items;', '/**'),
        section('static bool connection_state_with_ros2_node = false;', '/**'),
        section('void update_goal_velocity_from_3values(void)\n{'),
        section('static void dxl_slave_write_callback_func(uint16_t item_addr,',
                '    case ADDR_MODEL_INFORM:'),
        section('    case ADDR_MOTOR_TORQUE:', '    case ADDR_PROFILE_ACC_L:'),
        '  }\n  (void)dxl_err_code;\n}',
        # The pinned status updater assigns pre_time_dxl without using it.
        # Keep the upstream body intact and limit the diagnostic to this function.
        '#pragma GCC diagnostic push',
        '#pragma GCC diagnostic ignored "-Wunused-but-set-variable"',
        section('void update_motor_status(uint32_t interval_ms)\n{'),
        '#pragma GCC diagnostic pop',
        section('void TurtleBot3Core::run()'),
        'void register_callbacks() {',
        section('  dxl_slave.setWriteCallbackFunc(', '  // Check connection state with motors.'),
        '}',
        '#ifdef PINNED_MOTOR',
        'void boot_motor_path() { bool ret;',
        section('  // Setting for Dynamixel motors', '  // Setting for IMU'),
        section('  // Check connection state with motors.', '  if (p_tb3_model_info->has_manipulator'),
        section('  // Init IMU ', '  //To indicate'),
        '  (void)ret; }',
        '#endif',
    ]
    (folder / 'upstream.inc').write_text('\n'.join(snippets) + '\n')
    return compile_probe(folder, variant)


def include_motor_driver(folder, root):
    # Older two-file fixtures can still exercise the loop with the motor
    # double. With the full checkout replace that double down to syncWrite.
    if not (root / MOTOR_HEADER).exists() and not (root / MOTOR_CPP).exists():
        return
    for name, digest in [
        (MOTOR_CPP, 'e4611ed5d4eed93fe6260a8b08c3797d7e2a342b74852be63be25d4d8b3f0956'),
        (MOTOR_HEADER, 'd46892328c6552875d8db991ab71a1d16fd01487ed2f34f736928b53d295b429'),
    ]:
        target = folder / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(pinned(root / name, digest))
    subprocess.run(['git', 'apply', HERE / 'motor_feedback.patch'], cwd=folder, check=True)
    header = (folder / MOTOR_HEADER).read_text()
    cpp = (folder / MOTOR_CPP).read_text()
    (folder / 'motor_decl.inc').write_text(
        header[header.index('class Turtlebot3MotorDriver'):header.index('#endif')])
    (folder / 'motor_output.inc').write_text(
        cpp[cpp.index('const uint16_t LIMIT_X_MAX_VELOCITY'):cpp.index('/* DYNAMIXEL Information')]
        + cpp[cpp.index('bool Turtlebot3MotorDriver::init'):
              cpp.index('Dynamixel2Arduino& Turtlebot3MotorDriver::getDxl')]
        + cpp[cpp.index('bool Turtlebot3MotorDriver::set_torque'):
              cpp.index('bool Turtlebot3MotorDriver::get_torque')]
        + cpp[cpp.index('bool Turtlebot3MotorDriver::write_velocity'):
              cpp.index('bool Turtlebot3MotorDriver::write_profile_acceleration')]
        + cpp[cpp.index('bool Turtlebot3MotorDriver::control_motors'):])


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
    include_motor_driver(folder, root)
    return stock, upstream(folder, target.read_text(), header, 'CANDIDATE')


def test_stock_retains_goal_at_520ms(probes):
    subprocess.run([probes[0], 'fast'], timeout=3, check=True)


@pytest.mark.parametrize('case', [
    'expiry_during_read', 'read_fault_before_packet',
    'expiry_during_send', 'before_expiry', 'failed_once', 'expired_zero_failed',
    'between_ticks', 'between_ticks_partial', 'between_ticks_no_link',
    'between_ticks_bus_fault',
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


@pytest.mark.parametrize('case', [
    'approved', 'no_new_beat', 'one_axis', 'no_output', 'failed_output',
    'lost_motor', 'lost_link', 'left_missing', 'right_missing', 'left_speed',
    'right_speed', 'left_goal', 'right_goal', 'creep', 'counter_extremes',
    'duplicate', 'future', 'before_output', 'stale_read', 'stale_output',
    'stale_axis', 'stale_review', 'stale_heartbeat', 'rejected_motion',
    'no_independent_stop', 'wrong_review', 'debug', 'rc100', 'button',
    'before_motion', 'before_motion_timeout', 'residual_register',
    'delayed_approval', 'after_link_loss', 'held_approval',
    'missing_zero', 'same_tick_zero', 'half_zero', 'split_zero',
    'normal_stop', 'after_normal_stop', 'turn_transition', 'inactive_motion',
    'linear_y', 'linear_z', 'angular_x', 'angular_y',
    'stale_start', 'overlap', 'first_linear', 'first_angular', 'duplicate_axis',
    'pair_expiry', 'finish_expiry', 'pair_fresh', 'partial_stop',
    'read_review_position', 'read_review_velocity', 'read_grant_position',
    'read_grant_velocity', 'read_motion_position', 'read_motion_velocity',
    'read_motion_both', 'read_success_alone',
])
def test_rearm(probes, case):
    subprocess.run([probes[1], 'rearm_' + case], timeout=3, check=True)


@pytest.fixture(scope='module')
def host69(probes):
    # probes leaves the pinned, patched upstream.inc in the private build directory.
    return compile_probe(probes[1].parent, 'HOST69')


@pytest.mark.parametrize('case', [
    'short', 'lost_sample', 'no_local_event', 'no_independent_stop',
    'missing_post_zero', 'expired_review', 'motion_then_loss',
    'gate_first_link', 'gate_stock', 'gate_foreign', 'gate_before_linked_zero', 'gate_short',
    'gate_no_local_event', 'gate_without_zero', 'gate_skipped_approval',
    'gate_write_phase', 'gate_write_event', 'gate_event_change', 'gate_old_command',
    'gate_premature_active', 'gate_expired', 'gate_replayed_ready', 'gate_motion_then_loss',
    'gate_stop_before_motion', 'gate_stuck_ready', 'gate_stop_in_motion', 'gate_stuck_commanded',
    'gate_ready_timeout', 'gate_approval_timeout',
])
def test_host69_board_approval(host69, case):
    subprocess.run([host69, case], timeout=3, check=True)


@pytest.mark.parametrize('case', [
    'approval', 'before_approval', 'held', 'held_across_stop', 'missing_zero',
    'same_loop_zero', 'expired_edge', 'readiness_lost', 'lost_during_read',
    'lost_during_send', 'no_stop', 'fresh_after_failure', 'no_status_refresh',
    'no_output_refresh', 'failed_packet', 'usb_backpressure', 'missed_reply', 'zero_only',
    'left_goal', 'right_goal', 'left_velocity', 'right_velocity', 'creep',
    'one_reply', 'wrong_id', 'short', 'long', 'left_error', 'right_alert',
    'failed_read', 'torque_lost', 'stale', 'timeout_during_read', 'feedback',
    'bad_left_echo', 'bad_right_echo', 'delayed_echo', 'pending_command',
    'read_before_zero', 'read_phase_only', 'read_event_only', 'read_split', 'read_failed',
    'button_raw', 'torque_short', 'torque_alert', 'torque_missing', 'torque_wrong_id',
    'torque_off', 'write_enable', 'write_profile', 'write_debug', 'write_recalibrate',
    'write_led', 'write_inactive', 'write_24bytes', 'unconfirmed_goal', 'failed_zero',
    'reappearing_goal', 'reappearing_velocity', 'late_missing_pair',
    'same_ms_feedback', 'stop_velocity', 'stop_invalid_pair', 'stop_failed_send',
])
def test_waffle_loop(probes, case):
    # Only packet, bus and physical input levels are injected. All decisions
    # and timestamps, including review number creation, belong to run().
    subprocess.run([probes[1], 'loop_' + case], timeout=3, check=True)


def test_unwired_firmware_stays_locked(probes):
    folder = probes[1].parent
    subprocess.run([compile_probe(folder, 'UNWIRED'), 'loop_unwired'], timeout=3, check=True)


@pytest.mark.parametrize('case', ['left_zero', 'right_zero', 'limited', 'failed_write'])
def test_driver_integer_targets(probes, case):
    if not (probes[1].parent / 'motor_decl.inc').exists():
        pytest.skip('Full pinned turtlebot3_ros2 motor driver required')
    subprocess.run([probes[1], 'loop_driver_' + case], timeout=3, check=True)


@pytest.mark.parametrize('case', [
    'startup', 'no_monitor', 'button', 'stale_goal', 'moving', 'incomplete', 'missing_torque',
    'failure_enable', 'monitor_drop', 'drift', 'failure_zero', 'torque_stuck', 'blocked_reenable',
])
def test_boot_and_torque(probes, case):
    if not (probes[1].parent / 'motor_decl.inc').exists():
        pytest.skip('Full pinned turtlebot3_ros2 motor driver required')
    subprocess.run([probes[1], 'boot_' + case], timeout=3, check=True)


@pytest.fixture(scope='module')
def bus_trial(probes):
    return compile_probe(probes[1].parent, 'BUS_TRIAL')


@pytest.mark.parametrize('case', [
    'approval', 'silent', 'late_zero', 'dropped_zero', 'lost_feedback', 'ignored_zero',
    'lost_monitor', 'no_motor_link', 'reconnect', 'reopen', 'disabled_left', 'disabled_right',
    'wrong_model', 'unexpected_lease', 'failed_at_boot', 'stuck_torque', 'no_cut',
    'reset_failure', 'read_expiry', 'idle_watchdog', 'idle_read', 'last_check', 'left_only',
    'normal', 'stop_drift', 'missed_stop', 'trip_after_motion',
])
def test_bus_trial(bus_trial, case):
    subprocess.run([bus_trial, case], timeout=3, check=True)


@pytest.fixture(scope='module')
def trial69(probes):
    return compile_probe(probes[1].parent, 'TRIAL69')


@pytest.mark.parametrize('case', [
    'gate_stock', 'gate_first_link', 'gate_before_linked_zero', 'gate_foreign',
    'gate_no_local_event', 'gate_without_zero', 'gate_skipped_approval',
    'gate_event_change', 'gate_old_command', 'gate_premature_active',
    'gate_stop_in_motion', 'gate_motion_then_loss', 'gate_write_event',
    'gate_write_phase', 'gate_ready_timeout', 'gate_approval_timeout',
])
def test_host69_with_terminal_inhibit(trial69, case):
    subprocess.run([trial69, case], timeout=3, check=True)


@pytest.fixture(scope='module')
def button_trial(probes):
    return compile_probe(probes[1].parent, 'BUTTON_TRIAL')


@pytest.mark.parametrize('case', [
    'release', 'sw2_motion', 'sw1_motion', 'sw2_idle', 'both', 'no_cut', 'boot_held',
    'too_short', 'too_long', 'bounce', 'gap', 'tx_fault', 'no_zero', 'cancel',
    'sw2_release', 'wrap', 'expiry', 'held_early', 'lost_stop', 'missed_feedback',
    'short_observed', 'mid_packet', 'mid_release',
])
def test_onboard_buttons(button_trial, case):
    subprocess.run([button_trial, case], timeout=3, check=True)


@pytest.fixture(scope='module')
def timer_probe(probes):
    return compile_probe(probes[1].parent, 'TIMER_PROBE')


TIMER_CASES = [
    'existing', 'wrong_model', 'tripped', 'asymmetric', 'button_at_boot', 'ignore_timer',
    'boot_timing', 'boot_timing_expired', 'moving_boot', 'no_echo', 'partial', 'unread', 'wrong_echo', 'stale', 'unframed',
    'no_review_zero', 'no_review_beat', 'tx_loss', 'ack_loss', 'button', 'replay',
    'early_move', 'silent', 'heartbeat_only', 'timer_lost', 'bad_feedback', 'wrap',
    'ignored_stop', 'failed_stop', 'pending_write', 'bad_reply_level',
    'stop_feedback_expired', 'ignored_zero_feedback_expired',
    'parked_right_speed', 'parked_ticks_only',
    'pulse_both_moving',
]


@pytest.mark.parametrize('case', TIMER_CASES)
def test_timer_cutoff(timer_probe, case):
    subprocess.run([timer_probe, case], timeout=3, check=True)


@pytest.fixture(scope='module')
def guarded_probes(probes, tmp_path_factory):
    return stop_probes(probes, tmp_path_factory, 'guarded')


@pytest.fixture(scope='module')
def parked_probes(probes, tmp_path_factory):
    return stop_probes(probes, tmp_path_factory, 'parked')


def stop_probes(probes, tmp_path_factory, profile):
    from firmware_build import HEADERS, TRIAL_HEADERS, apply_stop_profile
    folder = tmp_path_factory.mktemp(profile)
    original = probes[1].parent
    core = (folder / CPP).parent
    core.mkdir(parents=True)
    shutil.copyfile(original / CPP, folder / CPP)
    for name in (*HEADERS, *TRIAL_HEADERS, 'motor_timer_setup.hpp'):
        shutil.copyfile(HERE / name, core / name)
    for item in original.glob('motor_*.inc'):
        shutil.copyfile(item, folder / item.name)
    apply_stop_profile(folder, profile)
    for item in core.glob('*.hpp'):
        # The #69 host and board include the same WheelStatus definition.
        if item.name != 'wheel_status.hpp':
            shutil.copyfile(item, folder / item.name)
    header = (Path(os.environ['OPENCR_WAFFLE_SRC']) / HEADER).read_text()
    timer = upstream(folder, (folder / CPP).read_text(), header, 'TIMER_PROBE')
    return timer, compile_probe(folder, 'TIMER69')


@pytest.mark.parametrize('case', TIMER_CASES + [
    'guard_stop_boundary', 'guard_stop_wrap', 'guard_stop_ignored', 'settle_installed',
    'guard_stop_expiry', 'guard_stop_new_beat', 'guard_stop_read_crosses_expiry',
    'guard_stop_usb_loss', 'guard_report_both', 'guard_report_left', 'guard_report_right',
    'guard_report_ignored', 'guard_report_partial', 'guard_report_late',
])
def test_first_stop_observation(guarded_probes, case):
    subprocess.run([guarded_probes[0], case], timeout=3, check=True)


@pytest.mark.parametrize('case', [
    'parked_transient', 'parked_persistent', 'parked_moved', 'parked_missing',
    'parked_expired', 'parked_twice', 'parked_goal', 'parked_right_speed',
    'moving_boot', 'pulse_both_moving', 'guard_report_left', 'guard_stop_expiry',
])
def test_parked_recheck(parked_probes, case):
    subprocess.run([parked_probes[0], case], timeout=3, check=True)


@pytest.fixture(scope='module')
def timer69(probes):
    return compile_probe(probes[1].parent, 'TIMER69')


HOST_TIMER_CASES = [
    'normal_stop', 'missing_echo', 'altered_echo', 'heartbeat_only', 'host_loss',
    'echo_ack_loss', 'missing_review', 'early_motion', 'replayed_token', 'lost_timer',
]


@pytest.mark.parametrize('case', HOST_TIMER_CASES)
def test_timer69(timer69, case):
    subprocess.run([timer69, case], timeout=3, check=True)


@pytest.mark.parametrize('case', HOST_TIMER_CASES)
def test_guarded_timer69(guarded_probes, case):
    subprocess.run([guarded_probes[1], case], timeout=3, check=True)


@pytest.fixture(scope='module')
def settling_probes(probes, tmp_path_factory):
    folder = tmp_path_factory.mktemp('settling')
    original = probes[1].parent
    (folder / CPP).parent.mkdir(parents=True)
    shutil.copyfile(original / CPP, folder / CPP)
    for item in original.glob('motor_*.inc'):
        shutil.copyfile(item, folder / item.name)
    subprocess.run(['git', 'apply', HERE / 'settling.patch'], cwd=folder, check=True)
    header = (Path(os.environ['OPENCR_WAFFLE_SRC']) / HEADER).read_text()
    timer = upstream(folder, (folder / CPP).read_text(), header, 'TIMER_PROBE')
    return timer, compile_probe(folder, 'TIMER69')


def test_installed_residual_inhibits(timer_probe):
    subprocess.run([timer_probe, 'settle_installed'], timeout=3, check=True)


@pytest.mark.parametrize('case', TIMER_CASES + [
    'settle_left', 'settle_right', 'settle_both', 'settle_wrap',
    'settle_bad_goal', 'settle_bad_read', 'settle_no_host', 'settle_early_motion',
    'settle_tx_loss', 'settle_malformed', 'settle_button', 'settle_repeat_beat',
    'settle_silence', 'settle_timer_lost',
    'settle_late', 'settle_second_bad', 'settle_second_goal', 'settle_persistent',
])
def test_settling(settling_probes, case):
    subprocess.run([settling_probes[0], case], timeout=3, check=True)


@pytest.mark.parametrize('case', HOST_TIMER_CASES)
def test_settling_timer69(settling_probes, case):
    subprocess.run([settling_probes[1], case], timeout=3, check=True)
