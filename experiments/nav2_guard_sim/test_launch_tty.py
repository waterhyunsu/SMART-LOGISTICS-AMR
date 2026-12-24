"""A parent-only SIGINT requires Jazzy launch to signal its own children."""
import subprocess
from unittest.mock import Mock

from . import trial


def test_launch_never_inherits_interactive_stdin(monkeypatch):
    popen = Mock()
    monkeypatch.setattr(trial.subprocess, 'Popen', popen)
    env, log = {}, object()
    assert trial.start_launch(env, log) is popen.return_value
    popen.assert_called_once_with(
        ['ros2', 'launch', '--noninteractive', str(trial.WORLD)],
        stdin=subprocess.DEVNULL, stdout=log, stderr=log, env=env, start_new_session=True)
