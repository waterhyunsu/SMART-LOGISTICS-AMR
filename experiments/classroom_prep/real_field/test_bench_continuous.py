"""The isolated navigator client must release its executor even on cancellation."""
from unittest.mock import Mock

import pytest

from .bench_continuous import _client_loop


@pytest.mark.parametrize('result', ['ok', 'failed', 'occupied'])
def test_owner_loop_owns_only_one_node(monkeypatch, result):
    import rclpy.executors
    node = Mock()
    executor = Mock()
    executor.add_node.return_value = result != 'occupied'
    factory = Mock(return_value=executor)
    monkeypatch.setattr(rclpy.executors, 'SingleThreadedExecutor', factory)

    def run():
        with _client_loop(node) as spin:
            for _ in range(3):
                spin(timeout_sec=.002)
            if result == 'failed':
                raise RuntimeError('simulated failure')

    if result == 'ok':
        run()
    else:
        reason = 'could not join' if result == 'occupied' else 'simulated failure'
        with pytest.raises(RuntimeError, match=reason):
            run()
    factory.assert_called_once_with(context=node.context)
    executor.add_node.assert_called_once_with(node)
    if result == 'occupied':
        executor.spin_once.assert_not_called()
        executor.remove_node.assert_not_called()
    else:
        assert executor.spin_once.call_count == 3
        executor.remove_node.assert_called_once_with(node)
    executor.shutdown.assert_called_once_with()


def test_only_count_simultaneous_part_of_probe_gap():
    from .bench_continuous import _overlap
    samples = [(1., 2., 1., 0.), (3., 4., 1., 0.), (6., 8., 2., 0.)]
    assert _overlap(2., 3., samples) == 0.
    assert _overlap(1.5, 3.25, samples) == .5
    assert _overlap(6.25, 6.75, samples) == .5
    assert _overlap(1., 2., []) == 0.
