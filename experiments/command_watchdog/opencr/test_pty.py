"""Offline only. Build against a separate, hash-checked staged wrapper and SDK."""
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

import pytest

from experiments.command_watchdog import mock_opencr
from experiments.command_watchdog.stage_driver import stage

HERE = Path(__file__).resolve().parent


@pytest.fixture(scope="module")
def trial(tmp_path_factory):
    if os.getenv("MOVEIT_TEST_JAZZY_SDK") == "1":
        sdk = Path("/opt/ros/jazzy")
        library = [sdk / "lib/libdynamixel_sdk.so"]
    elif os.getenv("DXL_CPP") and os.getenv("TB3_SOURCE"):
        sdk = Path(os.environ["DXL_CPP"]).resolve()
        lib = sdk / "build/linux64"
        library = [f"-L{lib}", f"-Wl,-rpath,{lib}", "-ldxl_x64_cpp"]
    else:
        pytest.skip("Set TB3_SOURCE and DXL_CPP or opt in to the installed Jazzy SDK")
    tmp = tmp_path_factory.mktemp("opencr")
    driver = tmp / "node"
    stage(Path(os.environ["TB3_SOURCE"]), driver)
    # No ROS logging library needed for this standalone SDK translation unit.
    (tmp / "rcutils").mkdir()
    (tmp / "rcutils/logging_macros.h").write_text(
        '#include <cstdio>\n'
        '#define RCUTILS_LOG_ERROR_NAMED(logger, ...) std::fprintf(stderr, __VA_ARGS__)\n'
        + "".join(f"#define RCUTILS_LOG_{level}_NAMED(...) ((void)0)\n"
                  for level in ("INFO", "WARN", "DEBUG")))
    binary = tmp / "trial"
    subprocess.run([
        "g++", "-std=c++17", "-pthread", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=undefined", "-fno-sanitize-recover=all",
        f"-I{tmp}", f"-I{driver}/include", f"-isystem{sdk}/include",
        HERE / "pty_trial.cpp", driver / "src/dynamixel_sdk_wrapper.cpp",
        *library, "-o", binary,
    ], check=True)
    return binary


@pytest.mark.parametrize("mode", [
    "normal", "expiry", "revoke", "silence", "mismatch", "coast", "lost_stop",
    "lost_write", "lost_read", "frozen", "torque", "term", "left", "right",
    "button", "battery", "calibration", "tight_left", "tight_right",
])
def test_wire(trial, mode):
    with mock_opencr.MockOpenCR() as board:
        with subprocess.Popen([trial, str(board._slave), mode], pass_fds=(board._slave,),
                              stdout=subprocess.PIPE, text=True) as process:
            try:
                until = time.monotonic() + 4
                while not any(v for _, v, _ in board.commands):
                    assert process.poll() is None and time.monotonic() < until, board.commands[-3:]
                    time.sleep(.005)
                if mode == "term":
                    process.send_signal(signal.SIGTERM)
                elif mode == "torque":
                    board.set_mock_torque(False)
                elif mode == "button":
                    board._memory[26] = 1
                elif mode == "battery":
                    struct.pack_into("<i", board._memory, 42, 1119)
                elif mode == "calibration":
                    board._memory[59] = 1
                elif mode == "frozen":
                    board.freeze_clock = True
                elif mode == "lost_write":
                    board.drop_writes = True
                elif mode == "lost_read":
                    board.delay_read = .25
                elif mode == "lost_stop":
                    board.drop_next_stop_ack = True
                elif mode == "coast":
                    board.hold_wheels = True
                elif mode in ("left", "right", "tight_left", "tight_right"):
                    update = board._update_wheels

                    def stalled(now):
                        l_speed, r_speed = board._velocity
                        if mode.startswith("tight") and (l_speed or r_speed):
                            # Same hypothetical rounding as continuous/session_test.cpp.
                            w = .07 if mode == "tight_left" else -.07
                            board._velocity = tuple(round((.01 + sign*.1435*w) /
                                                          (.229*.0034557519189487725))
                                                    for sign in (-1, 1))
                        elif not mode.startswith("tight"):
                            board._velocity = (0, r_speed) if mode == "left" else (l_speed, 0)
                        update(now)

                    board._update_wheels = stalled
                output, _ = process.communicate(timeout=6)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
            assert process.returncode == 0, output
        time.sleep(.04)
        commands = board.commands
        start = next(i for i, (_, v, _) in enumerate(commands) if v)
        stop = next(i for i in range(start, len(commands)) if commands[i][1:] == (0, 0))
        sent = {"tight_left": (1, 7), "tight_right": (1, -7)}.get(mode, (2, 3))
        assert all(pair[1:] == sent for pair in commands[start:stop])
        if mode in ("left", "right", "tight_left", "tight_right"):
            assert .47 <= commands[stop][0] - commands[start][0] < .7
            # The mock must actually have reported the requested wheel held
            # while the other advanced. A generic early fault is not evidence.
            moving = [(l, r) for t, l, r in board.wheels
                      if commands[start][0] < t < commands[stop][0]]
            side = 0 if mode.endswith("left") else 1
            assert any(pair[side] == 0 and pair[1 - side] > 0 for pair in moving), moving
        if mode in ("lost_read", "lost_write", "lost_stop", "frozen"):
            assert board.first_fault is not None
            assert commands[start][0] <= board.first_fault <= commands[stop][0]
        assert all(pair[1:] == (0, 0) for pair in commands[stop:])
        if mode == "normal":
            assert commands[stop][0] - commands[start][0] > 1
            # One matched board read per motion packet. A silent watchdog
            # tick must not transmit the old sample as another command.
            assert stop - start == 42 - 9
            assert len([t for t, l, r in board.wheels if t > commands[stop][0] and not (l or r)]) >= 4
        if mode == "revoke":
            assert stop - start == 14 - 9
            # Zero must arrive before the next read, not on its submission.
            assert commands[stop][0] < board.wheels[14][0]
        expected = {"normal": "confirmed", "revoke": "confirmed", "term": "closing", "coast": ""}
        assert output.strip() == expected.get(mode, "fault")


def test_process_loss_and_reconnect(trial):
    # SIGKILL bypasses destructors. This mock has no board-side braking.
    with mock_opencr.MockOpenCR() as board:
        args = [trial, str(board._slave)]
        with subprocess.Popen([*args, "normal"], pass_fds=(board._slave,)) as process:
            try:
                until = time.monotonic() + 4
                while not any(v for _, v, _ in board.commands):
                    assert process.poll() is None and time.monotonic() < until, board.commands[-3:]
                    time.sleep(.005)
            finally:
                process.kill()
                process.wait()
        time.sleep(.05)
        assert board.commands[-1][1:] == (2, 3)
        assert board.heartbeats
        count = len(board.heartbeats)
        time.sleep(.25)
        assert len(board.heartbeats) == count
        first = len(board.commands)
        # A fresh process cannot continue the old goal. Even if the board
        # already stopped independently, velocity without new approval fails.
        board._velocity = (0, 0)
        result = subprocess.run([*args, "reconnect"], pass_fds=(board._slave,),
                                capture_output=True, timeout=5, check=True, text=True)
        assert result.stdout.strip() == "fault"
        assert len(board.commands) > first
        assert all(not (v or w) for _, v, w in board.commands[first:])


def test_missing_sample_before_first_motion(trial):
    with mock_opencr.MockOpenCR() as board:
        result = subprocess.run(
            [trial, str(board._slave), "missing"], pass_fds=(board._slave,),
            capture_output=True, timeout=5, check=True, text=True)
        time.sleep(.04)
        assert board.commands
        assert [(v, w) for _, v, w in board.commands if v or w] == []
        assert result.stdout.strip() == "missing locked", result.stderr
