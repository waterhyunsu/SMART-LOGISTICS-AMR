"""No ROS graph. Check only the optional no-motion request loop."""
from unittest.mock import Mock

import pytest

pytest.importorskip('std_srvs.srv')
import experiments.nav2_guard_sim.locked_rpp.amcl_updates as updates


@pytest.fixture
def local():
    node = Mock()
    node.count_services.return_value = 1
    node.count_publishers.return_value = 0
    node.get_service_names_and_types_by_node.return_value = [
        ('/request_nomotion_update', ['std_srvs/srv/Empty'])]
    node.get_clock().ros_time_is_active = False
    client = node.create_client.return_value
    client.service_is_ready.return_value = True
    return node, client


def test_single_pending_request_and_cleanup(local):
    node, client = local
    with updates.f75_amcl_updates(node):
        period, tick = node.create_timer.call_args.args
        assert period == .05
        tick()
        future = client.call_async.return_value
        future.done.return_value = False
        tick()
        assert client.call_async.call_count == 1
        future.done.return_value = True
        future.result.return_value = updates.Empty.Response()
        tick()
        assert client.call_async.call_count == 2
    node.destroy_timer.assert_called_once()
    node.destroy_client.assert_called_once_with(client)
    node.create_publisher.assert_not_called()


def test_unavailable_or_duplicate_service_and_timeout(local, monkeypatch):
    node, client = local
    with updates.f75_amcl_updates(node):
        tick = node.create_timer.call_args.args[1]
        node.count_services.return_value = 2
        with pytest.raises(RuntimeError):
            tick()
        node.count_services.return_value = 1
        monkeypatch.setattr(updates, 'monotonic_ns', iter([1, 180000001]).__next__)
        tick()
        with pytest.raises(TimeoutError):
            tick()
        assert client.call_async.call_count == 1
