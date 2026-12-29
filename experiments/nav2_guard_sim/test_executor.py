"""No ROS initialization or subprocess. Exercise the trial's executor ownership."""
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from . import trial


@pytest.fixture
def run(monkeypatch, tmp_path):
    events = Mock()
    node, executor = events.node, events.executor
    node.executor = executor
    events.create_node.return_value = node
    events.make_executor.return_value = executor
    fake = SimpleNamespace(init=events.init, create_node=events.create_node,
                           try_shutdown=events.try_shutdown)
    monkeypatch.setitem(sys.modules, 'rclpy', fake)
    monkeypatch.setitem(sys.modules, 'rclpy.executors',
                        SimpleNamespace(SingleThreadedExecutor=events.make_executor))
    monkeypatch.setitem(sys.modules, 'rclpy.parameter', SimpleNamespace(Parameter=Mock()))
    monkeypatch.setattr(sys, 'argv', ['trial', '--log', str(tmp_path/'launch.log')])
    monkeypatch.setattr(trial, 'require_isolation', events.isolate)
    monkeypatch.setattr(trial, 'start_launch', events.launch)
    monkeypatch.setattr(trial, 'start_gazebo', events.gazebo)
    monkeypatch.setattr(trial, 'finish_launch', events.finish)
    monkeypatch.setattr(trial, 'verify', events.verify)
    monkeypatch.setattr(trial, 'monotonic', iter([0., 1., 2., 3.]).__next__)
    # main assigns this variable. Restore the original after each test.
    monkeypatch.setenv('GZ_PARTITION', 'test')
    node.get_node_names.return_value = ['guard_trial']
    events.launch.return_value.returncode = 0
    events.verify.return_value = {}
    return events


def test_refuse_nonisolated_trial_before_ros_init(run):
    run.isolate.side_effect = ValueError('not isolated')
    with pytest.raises(ValueError, match='not isolated'):
        trial.main()
    assert run.mock_calls == [call.isolate()]


@pytest.mark.parametrize('failure', ['none', 'occupied', 'verification'])
def test_one_executor_per_trial_even_on_failure(run, failure):
    if failure == 'none':
        trial.main()
    else:
        if failure == 'occupied':
            run.node.get_node_names.return_value = ['another']
        else:
            run.verify.side_effect = RuntimeError('verification failed')
        with pytest.raises(RuntimeError, match=failure):
            trial.main()
    run.make_executor.assert_called_once_with(context=run.node.context)
    run.executor.add_node.assert_called_once_with(run.node)
    count = 1 if failure == 'occupied' else 2
    assert run.executor.spin_once.call_args_list == [call(timeout_sec=.05)] * count
    if failure == 'occupied':
        run.launch.assert_not_called()
    else:
        run.finish.assert_called_once()
    assert run.mock_calls[-4:] == [
        call.executor.remove_node(run.node), call.executor.shutdown(),
        call.node.destroy_node(), call.try_shutdown()]


def test_executor_construction_failure_still_closes_node_and_ros(run):
    run.make_executor.side_effect = RuntimeError('no executor')
    with pytest.raises(RuntimeError, match='no executor'):
        trial.main()
    run.launch.assert_not_called()
    assert run.mock_calls[-2:] == [call.node.destroy_node(), call.try_shutdown()]


@pytest.mark.parametrize('mode', ['log', 'exit', 'teardown'])
def test_verification_error_preserves_concurrent_shutdown_failure(run, mode):
    run.verify.side_effect = RuntimeError('command expired')
    if mode == 'log':
        def crash(_env, log):
            log.write('[ERROR] bridge died')
            return run.launch.return_value
        run.launch.side_effect = crash
    elif mode == 'exit':
        run.launch.return_value.returncode = 1
    else:
        run.finish.side_effect = RuntimeError('ROS launch required SIGTERM')
    with pytest.raises(RuntimeError, match='command expired') as error:
        trial.main()
    assert 'additional launch/teardown failure' in error.value.__notes__[0]
    run.finish.assert_called_once()


def test_clean_navigation_fails_if_launch_died(run):
    run.launch.return_value.returncode = 1
    with pytest.raises(RuntimeError, match='simulation launch or node error'):
        trial.main()


def test_gazebo_timeout_cannot_hide_ros_launch_error(run):
    run.launch.return_value.returncode = 1
    run.finish.side_effect = RuntimeError('Gazebo timeout')
    with pytest.raises(RuntimeError, match='Gazebo timeout / simulation launch or node error'):
        trial.main()
