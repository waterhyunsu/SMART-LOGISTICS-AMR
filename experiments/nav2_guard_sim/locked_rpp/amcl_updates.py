"""Opt-in PC-side F75 AMCL updates. No pose publication or motion commands."""
from contextlib import contextmanager
from time import monotonic_ns

from std_srvs.srv import Empty


@contextmanager
def f75_amcl_updates(node):
    """Run on the existing serialized PC executor while AMCL is active.

    Request a filter update on the next scan, at most one request in flight.
    A response only confirms service completion. The field owner must still
    verify original scan and pose stamps, source, convergence and safety.
    """
    name = '/request_nomotion_update'
    client = node.create_client(Empty, name)
    pending = None
    sent = 0

    def tick():
        nonlocal pending, sent
        if (node.get_clock().ros_time_is_active or node.count_publishers('/clock')
                or node.count_services(name) != 1 or not client.service_is_ready()
                or dict(node.get_service_names_and_types_by_node('amcl', '/')).get(name)
                != ['std_srvs/srv/Empty']):
            raise RuntimeError('expected one active AMCL no-motion service')
        now = monotonic_ns()
        if pending is not None:
            if now - sent >= 180_000_000:
                raise TimeoutError('AMCL no-motion service stalled')
            if not pending.done():
                return
            if type(pending.result()) is not Empty.Response:
                raise RuntimeError('AMCL no-motion request failed')
        sent = now
        pending = client.call_async(Empty.Request())

    try:
        timer = node.create_timer(.05, tick)
        try:
            yield
        finally:
            node.destroy_timer(timer)
    finally:
        node.destroy_client(client)
