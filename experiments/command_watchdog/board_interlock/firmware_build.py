"""Compile the offline Waffle candidate. No port discovery or upload commands."""
import argparse
import os
import shlex
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
OPENCR = '68ec75d8a400949580ecf263e0105ea9743b878e'
DYNAMIXEL = '89f1387f6973a4acf4911785d741db2b99afa2bb'
HEADERS = ('wheel_guard.hpp', 'wheel_io.hpp', 'wheel_status.hpp', 'wheel_transport.hpp')
TRIAL_HEADERS = ('wheel_watchdog.hpp', 'bus_stop.hpp', 'fault_bus.hpp', 'wheel_fault.hpp')


def check_source(root, revision):
    def git(*args):
        return subprocess.check_output(['git', '-C', root, *args], text=True).strip()

    if (not (root / '.git').exists() or git('rev-parse', 'HEAD') != revision
            or git('status', '--porcelain', '--untracked-files=all', '--ignored')):
        raise ValueError(f'expected clean source checkout at {revision}')


def _require(depfile, required):
    # Arduino may silently use another installed library with the same name.
    text = depfile.read_text().replace('\\\n', ' ')
    deps = {Path(s).resolve() for s in shlex.split(text.split(':', 1)[1])}
    if not all(path.resolve() in deps for path in required):
        raise ValueError('missing candidate or pinned driver dependencies')


def verify_dependencies(depfile, core, dxl, exercise=False, buttons=False, timer=False,
                        settling=False):
    motor = core.parents[1] / 'include/turtlebot3/turtlebot3_motor_driver.h'
    shared = [dxl / 'src/Dynamixel2Arduino.h', motor]
    required = [core / name for name in ('turtlebot3.cpp', *HEADERS)]
    if buttons:
        required.append(core / 'wheel_buttons.hpp')
    if timer:
        required.append(core / 'motor_timer_setup.hpp')
    if settling:
        required.append(core / 'settling.hpp')
    if exercise or buttons or timer:
        required.extend(core / name for name in TRIAL_HEADERS)
    if exercise or buttons:
        required.append(core / 'inert_inputs.hpp')
    _require(depfile, required + shared)
    _require(depfile.with_name('turtlebot3_motor_driver.cpp.d'),
             [core / 'turtlebot3_motor_driver.cpp', *shared])


def apply_stop_profile(library, profile):
    # Keep the archived diagnostic image reproducible without a private source tree.
    for name in ('boot_observation.patch', 'stop_observation.patch'):
        subprocess.run(['git', 'apply', HERE / name], cwd=library, check=True)
    if profile in ('guarded', 'parked'):
        subprocess.run(['git', 'apply', HERE / 'stop_guard.patch'], cwd=library, check=True)
    if profile == 'parked':
        subprocess.run(['git', 'apply', HERE / 'parked_recheck.patch'], cwd=library, check=True)


def build(opencr, dxl, out, cli, gcc, exercise=False, buttons=False, timer=False, settling=False,
          stop_profile=None):
    if stop_profile and (not timer or settling):
        raise ValueError('--stop-profile requires --motor-timer without --settling-trial')
    if settling and not timer:
        raise ValueError('settling requires --motor-timer')
    if sum((exercise, buttons, timer)) > 1:
        raise ValueError('choose one trial input')
    check_source(opencr, OPENCR)
    check_source(dxl, DYNAMIXEL)
    if any(out.is_relative_to(path) for path in (opencr, dxl, HERE)):
        raise ValueError('use a separate build folder')
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    # No configuration or libraries from the default user sketchbook.
    user = out / 'user'
    board = opencr / 'arduino/opencr_arduino/opencr'
    platform = user / 'hardware/OpenCR/OpenCR'
    platform.parent.mkdir(parents=True)
    platform.symlink_to(board, target_is_directory=True)
    library = out / 'turtlebot3_ros2'
    shutil.copytree(board / 'libraries/turtlebot3_ros2', library)
    core = library / 'src/turtlebot3'
    for source in (core / 'turtlebot3.cpp', core / 'turtlebot3_motor_driver.cpp',
                   library / 'include/turtlebot3/turtlebot3_motor_driver.h'):
        source.write_text(source.read_text(encoding='utf-8'), encoding='utf-8')
    subprocess.run(['git', 'apply', HERE / 'opencr.patch', HERE / 'motor_feedback.patch'],
                   cwd=library, check=True)
    if buttons:
        shutil.copyfile(HERE / 'wheel_buttons.hpp', core / 'wheel_buttons.hpp')
    if timer:
        shutil.copyfile(HERE / 'motor_timer_setup.hpp', core / 'motor_timer_setup.hpp')
        if settling:
            subprocess.run(['git', 'apply', HERE / 'settling.patch'], cwd=library, check=True)
            shutil.copyfile(HERE / 'settling.hpp', core / 'settling.hpp')
        for file in ('turtlebot3.cpp', 'turtlebot3_motor_driver.cpp'):
            source = core / file
            source.write_text('#define MOVEIT_BUS_TRIAL\n#define MOVEIT_MOTOR_TIMER\n'
                              + source.read_text())
    for name in HEADERS + (TRIAL_HEADERS if exercise or buttons or timer else ()):
        shutil.copyfile(HERE / name, core / name)
    if stop_profile:
        apply_stop_profile(library, stop_profile)
    if exercise or buttons:
        # The monitor has no writer on either offline image. A button
        # cannot replace the independent stop or trigger torque on boot.
        inputs = ('static volatile bool monitor_fixture;\n'
                  'static bool wheel_stop_ready() { return monitor_fixture; }\n')
        defines = '#define MOVEIT_BUS_TRIAL\n#define MOVEIT_WHEEL_INPUT_HEADER "inert_inputs.hpp"\n'
        if buttons:
            defines += '#define MOVEIT_BUTTON_TRIAL\n'
        else:
            inputs += ('static volatile bool edge_fixture;\n'
                       'static bool wheel_approval_high() { return edge_fixture; }\n')
        (core / 'inert_inputs.hpp').write_text(inputs)
        source = core / 'turtlebot3.cpp'
        source.write_text(defines + source.read_text())
    sketch = library / 'examples/turtlebot3_waffle'
    dest = out / 'build'
    subprocess.run([
        cli, 'compile', '--fqbn', 'OpenCR:OpenCR:OpenCR', '--jobs', '2',
        '--build-property', f'runtime.tools.opencr_gcc.path={gcc}',
        '--build-path', dest, '--library', library, '--library', dxl, sketch,
    ], cwd=out, env=dict(os.environ, ARDUINO_DIRECTORIES_USER=str(user)), check=True)
    dependency, = dest.glob('libraries/**/turtlebot3.cpp.d')
    verify_dependencies(dependency, core, dxl, exercise, buttons, timer, settling)
    binary = dest / 'turtlebot3_waffle.ino.elf'
    nm = gcc / 'bin/arm-none-eabi-nm'
    if subprocess.check_output([nm, '-u', binary], text=True).strip():
        raise ValueError('unresolved symbols in Waffle image')
    print('Waffle candidate linked. No upload or field authorization.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('opencr', type=Path)
    parser.add_argument('dxl', type=Path)
    parser.add_argument('out', type=Path, help='new private folder outside the checkouts')
    trial = parser.add_mutually_exclusive_group()
    trial.add_argument('--motor-timer', action='store_true',
                       help='build guarded XM430 timer and explicit host approval, no upload')
    parser.add_argument('--settling-trial', action='store_true',
                        help='offline ordinary-stop observation trial, requires --motor-timer')
    parser.add_argument('--stop-profile', choices=('installed', 'guarded', 'parked'),
                        help='offline diagnostic image, guarded stop, or guarded stop with one parked recheck')
    trial.add_argument('--button-trial', action='store_true',
                       help='compile SW1/SW2 inputs with an inert independent stop, offline only')
    trial.add_argument('--exercise-input', action='store_true',
                       help='also compile paths behind inert test inputs, never attach a board')
    parser.add_argument('--cli', default='arduino-cli')
    parser.add_argument('--gcc', type=Path, default=Path('/usr'))
    args = parser.parse_args()
    cli = shutil.which(args.cli)
    try:
        build(args.opencr.resolve(), args.dxl.resolve(), args.out.resolve(),
              str(Path(cli).resolve()) if cli else args.cli, args.gcc.resolve(),
              args.exercise_input, args.button_trial, args.motor_timer, args.settling_trial,
              args.stop_profile)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
