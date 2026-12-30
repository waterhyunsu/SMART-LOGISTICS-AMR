"""A successful stock build must never be accepted as the candidate."""
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent


def test_stock_or_wrong_deps_cannot_pass(tmp_path):
    from firmware_build import TRIAL_HEADERS, verify_dependencies

    core = tmp_path / 'library/src/turtlebot3'
    core.mkdir(parents=True)
    dxl = tmp_path / 'dxl'
    for path in ('turtlebot3.cpp', 'wheel_guard.hpp', 'wheel_io.hpp',
                 'wheel_status.hpp', 'wheel_transport.hpp'):
        (core / path).touch()
    (dxl / 'src').mkdir(parents=True)
    (dxl / 'src/Dynamixel2Arduino.h').touch()
    deps = list(core.iterdir()) + [dxl / 'src/Dynamixel2Arduino.h']
    motor = core / 'turtlebot3_motor_driver.cpp'
    header = core.parents[1] / 'include/turtlebot3/turtlebot3_motor_driver.h'
    other = tmp_path / 'turtlebot3_motor_driver.cpp.d'
    other.write_text(f'motor.o: {motor} {header} {deps[-1]}')
    deps.append(header)
    dest = tmp_path / 'turtlebot3.cpp.d'
    for missing in deps:
        dest.write_text('test.o: ' + ' '.join(str(x) for x in deps if x != missing))
        with pytest.raises(ValueError):
            verify_dependencies(dest, core, dxl)
    dest.write_text('test.o: ' + ' '.join(map(str, deps)))
    verify_dependencies(dest, core, dxl)
    extras = [core / x for x in (*TRIAL_HEADERS, 'inert_inputs.hpp')]
    for missing in extras:
        dest.write_text('test.o: ' + ' '.join(str(x) for x in deps + extras if x != missing))
        with pytest.raises(ValueError):
            verify_dependencies(dest, core, dxl, exercise=True)
    dest.write_text('test.o: ' + ' '.join(map(str, deps + extras)))
    verify_dependencies(dest, core, dxl, exercise=True)
    with pytest.raises(ValueError):
        verify_dependencies(dest, core, dxl, buttons=True)
    with dest.open('a') as stream:
        stream.write(f' {core / "wheel_buttons.hpp"}')
    verify_dependencies(dest, core, dxl, buttons=True)
    timer_deps = deps + [core / x for x in (*TRIAL_HEADERS, 'motor_timer_setup.hpp')]
    for missing in [*TRIAL_HEADERS, 'motor_timer_setup.hpp']:
        dest.write_text('test.o: ' + ' '.join(str(x) for x in timer_deps if x.name != missing))
        with pytest.raises(ValueError):
            verify_dependencies(dest, core, dxl, timer=True)
    dest.write_text('test.o: ' + ' '.join(map(str, timer_deps)))
    verify_dependencies(dest, core, dxl, timer=True)
    with pytest.raises(ValueError):
        verify_dependencies(dest, core, dxl, timer=True, settling=True)
    dest.write_text('test.o: ' + ' '.join(map(str, timer_deps + [core / 'settling.hpp'])))
    verify_dependencies(dest, core, dxl, timer=True, settling=True)
    other.write_text(f'motor.o: /wrong/turtlebot3_motor_driver.cpp {header} {deps[-2]}')
    with pytest.raises(ValueError):
        verify_dependencies(dest, core, dxl)


def test_missing_sources_cannot_create_build(tmp_path):
    out = tmp_path / 'out'
    run = subprocess.run([sys.executable, HERE / 'firmware_build.py', tmp_path, tmp_path, out],
                         capture_output=True, text=True)
    assert run.returncode and not out.exists()
    assert 'source' in run.stderr


@pytest.mark.parametrize('extra', [[], ['--button-trial'], ['--exercise-input']])
def test_settling_requires_timer(tmp_path, extra):
    out = tmp_path / 'out'
    result = subprocess.run([sys.executable, HERE / 'firmware_build.py', tmp_path, tmp_path,
                             out, '--settling-trial', *extra], capture_output=True, text=True)
    assert result.returncode and not out.exists()
    assert 'requires --motor-timer' in result.stderr


@pytest.mark.parametrize('extra', [[], ['--motor-timer', '--settling-trial']])
def test_stop_profile_is_for_the_timer_without_extra_reads(tmp_path, extra):
    out = tmp_path / 'out'
    result = subprocess.run([sys.executable, HERE / 'firmware_build.py', tmp_path, tmp_path,
                             out, '--stop-profile', 'guarded', *extra], capture_output=True, text=True)
    assert result.returncode and not out.exists()
    assert 'requires --motor-timer without --settling-trial' in result.stderr
