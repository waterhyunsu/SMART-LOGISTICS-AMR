"""Successful navigation never hides a failed ROS/Gazebo teardown."""
import signal
import subprocess
from unittest.mock import Mock, call

import pytest

from . import trial


@pytest.mark.parametrize('mode', ['clean', 'died', 'forced'])
def test_stop_bridge_before_gazebo(monkeypatch, mode):
    events = Mock()
    monkeypatch.setattr(trial, 'stop_gazebo', events.stop)
    monkeypatch.setattr(trial.os, 'killpg', events.kill)
    launch = events.launch
    launch.pid = 3
    launch.poll.return_value = 0 if mode == 'died' else None
    gazebo = object()
    if mode == 'forced':
        launch.wait.side_effect = [subprocess.TimeoutExpired('launch', 18), 0]
    if mode == 'clean':
        trial.finish_launch(launch, gazebo)
        assert events.mock_calls == [
            call.launch.poll(), call.launch.send_signal(signal.SIGINT),
            call.launch.wait(timeout=18), call.stop(gazebo)]
    else:
        with pytest.raises(RuntimeError):
            trial.finish_launch(launch, gazebo)
        assert events.mock_calls[-1] == call.stop(gazebo)
        if mode == 'forced':
            events.kill.assert_called_once_with(3, signal.SIGTERM)
        else:
            launch.send_signal.assert_not_called()


@pytest.mark.parametrize('log, code', [
    ('[ERROR] failed to terminate after SIGINT', 0),
    ('failed to terminate', 0), ('[ERROR] node died', 0), ('', 1)])
def test_shutdown_errors_are_never_filtered(log, code):
    with pytest.raises(RuntimeError):
        trial.check_launch(log, code, False)


def test_round_trip_still_checks_progress_plugin():
    with pytest.raises(RuntimeError):
        trial.check_launch('', 0, True)
    trial.check_launch('nav2_controller::PoseProgressChecker', 0, True)
