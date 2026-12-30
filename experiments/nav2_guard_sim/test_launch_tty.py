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


def test_f75_limits_only_local_software_render_workers(monkeypatch, tmp_path):
    popen = Mock()
    monkeypatch.setattr(trial.subprocess, 'Popen', popen)
    monkeypatch.delenv('LP_NUM_THREADS', raising=False)
    sdf = tmp_path / 'trial.sdf'
    sdf.touch()

    def workers(near):
        trial.start_gazebo(Mock(), sdf, object(), near_trip=near)
        return popen.call_args.kwargs['env'].get('LP_NUM_THREADS')

    assert workers(True) == '2'
    assert workers(False) is None
    assert 'LP_NUM_THREADS' not in trial.os.environ
    monkeypatch.setenv('LP_NUM_THREADS', '1')
    assert workers(True) == '1'
