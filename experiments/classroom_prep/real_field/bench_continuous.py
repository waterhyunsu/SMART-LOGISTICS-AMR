"""A console → Jazzy bt_navigator → virtual C++ watchdog. BENCH ONLY.

The navigator actually sends FollowPath. This capture-only server holds that
request until the synthetic exercise ends. No controller or velocity publisher.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, contextmanager
import math
from pathlib import Path
import tempfile
import threading
import time

import httpx

from .bench_navigator import bench
from .bench_watchdog import MemoryWatchdog, build
from .field_inputs import read_action_path
from .navigation import FieldNavigation, Observation
from .nav2_transport import Nav2Transport
from .planned_driver import PlannedDriver, Progress
from .plan_request import PlanRequest
from .progress import PlanUpdate, ProgressFrame
from .server import FieldSession, serve
from .web_control import FieldConsole


REV = 'synthetic_continuous'
POINTS = {'HOME': (0., 0., 0.), 'S1': (1.20, 0., math.pi / 2)}
ZERO = (0., 0.)


class Capture:
    def __init__(self):
        self.seen = set()
        self.canceled = set()
        self.started, self.finish, self.done = (threading.Event() for _ in range(3))

    def capture(self, handle):
        from nav2_msgs.action import FollowPath
        key = bytes(handle.goal_id.uuid).hex()
        result = FollowPath.Result()
        if (key in self.seen or not any(handle.goal_id.uuid) or self.started.is_set()
                or handle.request.controller_id != 'CaptureOnly'
                or len(handle.request.path.poses) != 1):
            handle.abort()
            return result
        self.seen.add(key)
        self.started.set()
        end = time.monotonic() + 130
        while not self.finish.wait(.002) and not handle.is_cancel_requested:
            if time.monotonic() > end:
                handle.abort()
                return result
        if handle.is_cancel_requested:
            handle.canceled()
            self.canceled.add(key)
        else:
            handle.succeed()
        self.done.set()
        return result


def _profile(name):
    # Separate turns and translations. Each step advances the virtual plant by
    # 50ms. The real action clock and HTTP deadlines are never accelerated.
    spin = [(0., .1)] * 314
    straight = [(.03, 0.)] * 800
    return straight + spin if name == 'S1' else spin + straight + spin*2


def _preview(request, stamp):
    from nav_msgs.msg import Path
    from .plan_pair import _pose
    p = request.goal.pose.position
    start, end = POINTS['HOME'], POINTS['S1']
    if (p.x, p.y) == start[:2]:
        start, end = end, start
    if request.use_start or request.goal.header.frame_id != 'map' or (p.x, p.y) != end[:2]:
        raise ValueError('unexpected preview request')
    a, b = _pose(start, stamp), _pose(end, stamp)
    return Path(header=a.header, poses=[a, b])


@contextmanager
def _client_loop(node):
    """Register once for planning and both legs. Never spin the planner node here."""
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor(context=node.context)
    try:
        if not executor.add_node(node):
            raise RuntimeError('bench client could not join executor')
        try:
            yield executor.spin_once
        finally:
            executor.remove_node(node)
    finally:
        executor.shutdown()


@contextmanager
def _timing_probe():
    """BENCH diagnostic only. No ROS node, shared lock or writes on the timed path."""
    import gc
    import multiprocessing
    from experiments.command_watchdog.continuous.pty_timing import watch

    ctx = multiprocessing.get_context('spawn')
    ready, done = ctx.Event(), ctx.Event()
    reader, writer = ctx.Pipe(duplex=False)
    process = ctx.Process(target=watch, args=(ready, done, writer), daemon=True)
    pauses = []
    collections = []
    started = None

    def observe(phase, info):
        nonlocal started
        if phase == 'start':
            started = time.monotonic()
        elif started is not None:
            collections.append((started, time.monotonic()))
            started = None

    process.start()
    writer.close()
    try:
        if not ready.wait(5):
            raise RuntimeError('independent timing probe unavailable')
        gc.callbacks.append(observe)
        try:
            yield pauses
        finally:
            gc.callbacks.remove(observe)
            done.set()
            if reader.poll(3):
                samples = reader.recv()
                for phase, begin, end in pauses:
                    gap = _overlap(begin, end, samples)
                    collection = _overlap(begin, end, collections)
                    print(f'BENCH {phase}: duration {(end-begin)*1000:.1f}ms, '
                          f'overlap probe {gap*1000:.1f}ms, GC {collection*1000:.1f}ms',
                          flush=True)
            else:
                print('BENCH timing probe missing', flush=True)
    finally:
        done.set()
        reader.close()
        process.join(1)
        if process.is_alive():
            process.terminate()
            process.join(1)


def _overlap(begin, end, intervals):
    return max((min(end, b) - max(begin, a) for a, b, *_ in intervals
                if a < end and b > begin), default=0.)


def _planner(b, spin):
    status = b.node.resolve_topic_name('/compute_path_to_pose') + '/_action/status'
    end = time.monotonic()+5.
    while time.monotonic() < end:
        pubs = b.node.get_publishers_info_by_topic(status)
        if len(pubs) == 1:
            return PlanRequest(b.node, bytes(pubs[0].endpoint_gid))
        spin(timeout_sec=.01)
    raise RuntimeError('missing planner')


def _leg(b, child, owner, port, console, api, worker, planner, name, *, interrupt, spin, pauses=None):
    from nav_msgs.msg import Odometry

    point = POINTS[name]
    pose = POINTS['HOME' if name == 'S1' else 'S1']
    for event in child.started, child.finish, child.done:
        event.clear()

    def observe(active=None, evidence=None):
        sample = Odometry()
        sample.header.frame_id, sample.child_frame_id = 'odom', 'base_footprint'
        sample.header.stamp = b.node.get_clock().now().to_msg()
        sample.pose.pose.position.x, sample.pose.pose.position.y = pose[:2]
        sample.pose.pose.orientation.z = math.sin(pose[2]/2)
        sample.pose.pose.orientation.w = math.cos(pose[2]/2)
        owner.odometry(sample, b'o'*16)
        idle = not active or child.done.is_set() and port.revoked
        owner.step(Observation(
            stamp=time.monotonic(), revision=REV, pose=pose, voltage=12., raw_near_hits=0,
            hw_ready=True, clearance=True, localized=True, navigation_ready=True,
            continuous_ready=True, brake_verified=True, comm_loss_verified=True,
            supervised=True, logistics_idle=True, stopped=idle, no_active_goal=idle,
            no_pending_dispatch=idle, clock_ok=True, goal_id=active, odom_gid=b'o'*16),
            plan=evidence)

    observe()
    proposal = api.post('prepare', json=dict(waypoint_id=name, map_revision=REV))
    proposal.raise_for_status()
    intent = console.pending()
    if not intent or intent.command_id != proposal.json()['command_id'] or intent.waypoint_id != name:
        raise RuntimeError('wrong pending request')
    plan_id = planner.begin(intent, point)
    while (result := planner.poll()) is None:
        spin(timeout_sec=.002)
    path, stamp = read_action_path(result.path, time.time_ns(), time.monotonic_ns())
    if result.proposal != intent or path != (pose[:2], point[:2]):
        raise RuntimeError('preview does not match proposal')
    observe()
    request = console.grant_and_submit(intent, owner.grant, plan_id=plan_id,
                                       path=path, plan_stamp=stamp)
    while (ticket := owner.reservation()) is None:
        if request.done():
            request.result()
            ticket = owner.reservation()
            if ticket is not None:
                break
        if time.monotonic()-stamp >= .18:
            raise RuntimeError('local reservation unavailable')
        spin(timeout_sec=.002)
    if ticket.command_id != intent.command_id or ticket.goal_uuid == plan_id:
        raise RuntimeError('unrelated reservation')
    goal = ticket.goal_uuid
    update = PlanUpdate(goal, plan_id, REV, stamp, path)
    profile = _profile(name)
    i = steps = 0
    previous = ZERO
    next_tick = time.monotonic()
    last_tick, longest = next_tick, 0.
    peak_spin = peak_cpu = 0.
    peak_observe = observe_cpu = peak_lookup = 0.
    cancellation = None
    while time.monotonic() - stamp < 125:
        while (remaining := next_tick - time.monotonic()) > 0:
            start, cpu = time.monotonic(), time.thread_time()
            spin(timeout_sec=min(.01, remaining))
            interval = time.monotonic() - start
            if pauses is not None and interval >= .05:
                pauses.append((name + ' spin', start, start + interval))
            if interval > peak_spin:
                peak_spin, peak_cpu = interval, time.thread_time() - cpu
        next_tick = time.monotonic() + .05
        if steps % 20 == 0:
            b.check()
        steps += 1
        x, y, yaw = pose
        v, w = previous
        pose = (x + .05*v*math.cos(yaw), y + .05*v*math.sin(yaw),
                math.remainder(yaw + .05*w, math.tau))
        cmd = ZERO
        if interrupt and i == 30 and cancellation is None:
            cancellation = worker.submit(api.post, intent.command_id + '/cancel')
        if child.started.is_set() and steps > 8 and not port.revoked:
            if i < len(profile):
                cmd = profile[i]
                i += 1
            else:
                child.finish.set()
        now = time.monotonic()
        longest = max(longest, now-last_tick)
        last_tick = now
        frame = ProgressFrame(goal, plan_id, REV, stamp, steps, now, pose, steps, now,
                              cmd, pose[:2])
        before, cpu = time.monotonic(), time.thread_time()
        observe(goal if steps > 1 else None, Progress(frame, update))
        elapsed = time.monotonic() - before
        if pauses is not None and elapsed >= .05:
            pauses.append((name + ' observe', before, before + elapsed))
        if elapsed > peak_observe:
            peak_observe, observe_cpu = elapsed, time.thread_time() - cpu
        update = None
        previous = cmd
        before = time.monotonic()
        status = owner.get(intent.command_id)['state']
        peak_lookup = max(peak_lookup, time.monotonic() - before)
        if status in ('ACCEPTED', 'NAVIGATING', 'CANCELING'):
            continue
        print(f"BENCH {name}: peak observe {peak_observe*1000:.1f}ms "
              f"(CPU {observe_cpu*1000:.1f}ms), peak lookup {peak_lookup*1000:.1f}ms", flush=True)
        last = port.last or {}
        expected = 'CANCELED' if interrupt else 'ARRIVED'
        if (status != expected or not child.done.is_set() or not port.revoked
                or (child.canceled != child.seen if interrupt else bool(child.canceled))
                or last.get('state') != 'confirmed' or goal in child.seen
                or (not interrupt and (i != len(profile) or abs(last['distance_m'] - 1.2) > .002))
                or (interrupt and (not cancellation or not 0 < last['distance_m'] < .1))):
            raise RuntimeError(f"unexpected {status} at tick {steps}, watchdog={last.get('reason')}, "
                               f"peak spin {peak_spin*1000:.1f}ms (CPU {peak_cpu*1000:.1f}ms), "
                               f"max owner gap {longest*1000:.1f}ms, call {(time.monotonic()-now)*1000:.1f}ms")
        if request.result(timeout=2)['goal_uuid'] != goal:
            raise RuntimeError('wrong HTTP reservation')
        if cancellation and cancellation.result(timeout=2).raise_for_status().json()['state'] != 'CANCELING':
            raise RuntimeError('unexpected cancel receipt')
        shown = api.get(str(api.base_url).rstrip('/')).raise_for_status().json()['receipt']
        if shown['state'] != expected or shown['goal_uuid'] != goal:
            raise RuntimeError('operator receipt differs')
        print(f"BENCH {name}: {status}, {last['distance_m']:.3f} synthetic m, "
              f"{last['elapsed_s']:.2f} virtual s, {steps} owner ticks, "
              f"max owner gap {longest*1000:.1f}ms, "
              f"peak spin {peak_spin*1000:.1f}ms (CPU {peak_cpu*1000:.1f}ms), wheels confirmed", flush=True)
        return goal
    raise RuntimeError('continuous bench timeout')


def verify(*, e_navigation=None, interrupt=False, pauses=None):
    child = Capture()
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        binary = build(folder)
        with (bench(child=child, preview=_preview) as b, _client_loop(b.node) as spin,
              closing(MemoryWatchdog(binary, time.monotonic)) as port):
            planner = _planner(b, spin)
            transport = Nav2Transport(b.node, lambda x, y: (x, y) in {p[:2] for p in POINTS.values()})
            driver = PlannedDriver(port, lambda a, b: all(
                -.05 <= x <= 1.25 and abs(y) < .05 for x, y in (a, b)), clock=time.monotonic)
            owner = FieldNavigation(folder/'a.db', REV, POINTS, transport, driver, bench=True)
            try:
                with serve(FieldSession(), navigation=owner) as link, FieldConsole(
                        *link, mode='BENCH', revision=REV, database=folder/'e.db',
                        e_navigation=e_navigation) as console, console.serve() as (http_port, secret):
                    with ThreadPoolExecutor(max_workers=1) as worker, httpx.Client(
                            base_url=f'http://127.0.0.1:{http_port}/api/field',
                            headers={'Authorization': 'Bearer '+secret},
                            trust_env=False, timeout=2.) as api:
                        route = ('S1',) if interrupt else ('S1', 'HOME')
                        ids = {_leg(b, child, owner, port, console, api, worker, planner, name,
                                    interrupt=interrupt, spin=spin, pauses=pauses)
                               for name in route}
                        if (len(ids) != len(route) or len(child.seen) != len(route)
                                or ids & child.seen or len(b.received) != len(route)):
                            raise RuntimeError('missing or duplicate goals')
            finally:
                child.finish.set()
                owner.close()
                planner.abort()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--with-e', action='store_true')
    parser.add_argument('--interrupt', action='store_true')
    parser.add_argument('--timing', action='store_true', help='compare slow callbacks with a separate 5ms timer')
    args = parser.parse_args()
    e = None
    if args.with_e:
        import app.navigation as e
    if args.timing:
        with _timing_probe() as delays:
            verify(e_navigation=e, interrupt=args.interrupt, pauses=delays)
    else:
        verify(e_navigation=e, interrupt=args.interrupt)
