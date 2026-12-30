"""Loopback HTTP entry point for operator-driven airport SIM missions."""
import argparse
import asyncio
from dataclasses import asdict
import sqlite3
import sys
from time import monotonic
from uuid import uuid4

from aiohttp import web
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.utilities import remove_ros_args

from logistics_msgs.msg import TaskStep
from mission_manager.local_discovery import dedicated_local_domain
from mission_manager.navigation_services import NavigationServices
from mission_manager.node import MissionManager
from mission_manager.robot_owner import LogisticsOwner
from mission_manager.persistence import RecoveryPending
from route_optimizer.cost_snapshot import load_snapshot


RECOVERY_LOOKUP_INTERVAL_SEC = 1.0
# C's exhaustive optimizer counts only the suffix after the protected goal.
MAX_PENDING_STEPS = 8


class InputConflict(ValueError):
    """The client supplied a stale identity or changed a registered job."""


class WebMission:
    def __init__(self, manager, navigation, revision, waypoints, *, stop_available=None,
                 commands=None, costs=None, auto_dispatch=False):
        # The paired MOCK binds both routes to the same ledger. The dedicated
        # airport SIM gateway exposes no standalone navigation routes.
        if auto_dispatch and (commands is not None or manager.state.slot_jobs is None):
            raise ValueError('automatic dispatch requires the dedicated two-beam SIM')
        self.auto_dispatch = auto_dispatch
        self._first_order = False
        self._hold = None
        self._operator_goal = None
        self._position = None
        self.commands = commands
        self._owner = (LogisticsOwner(commands, manager.state.mission_id)
                       if commands is not None else None)
        self.stop_available = stop_available
        self.manager = manager
        self.navigation = navigation
        self.revision = revision
        self.waypoints = waypoints
        self.authorized = False
        self._approved_ticket = None
        # Arrival reconciliation clears recovery_required before the operator reauthorizes.
        self._recovery_origin = 'restart' if manager.state.recovery_required else None
        self.next_recovery_lookup = 0.0
        if 'HOME' not in waypoints or manager.state.cost_revision not in (None, revision):
            raise ValueError('cost snapshot must contain HOME and match the stored mission')
        self._has_snapshot = costs is not None
        if self._has_snapshot:
            manager.bind_cost_snapshot(revision, costs)

    def check_mission(self, mission_id):
        if mission_id != self.manager.state.mission_id:
            raise InputConflict('mission_id differs from the active mission')

    def register(self, mission_id, job_id, pickup, dropoff):
        self.check_mission(mission_id)
        if pickup == dropoff or not {pickup, dropoff} <= self.waypoints:
            raise ValueError('choose two distinct waypoints from the configured cost snapshot')
        load = TaskStep(job_id=job_id, step_id=f'{job_id}-PICKUP',
                        kind=TaskStep.PICKUP, waypoint_id=pickup)
        unload = TaskStep(job_id=job_id, step_id=f'{job_id}-DROPOFF',
                          kind=TaskStep.DROPOFF, waypoint_id=dropoff,
                          prerequisite_ids=[load.step_id])
        state = self.manager.state
        stored = state.steps
        if any(step.job_id == job_id for step in stored.values()):
            if stored.get(load.step_id) != load or stored.get(unload.step_id) != unload:
                raise InputConflict('job_id already registered with different waypoints')
        else:
            if state.recovery_required or self._ownership_review():
                raise RecoveryPending('external step reconciliation required')
            if state.work_completed:
                raise InputConflict('mission is returning home or complete')
            if len(self._pending()) + 2 > MAX_PENDING_STEPS:
                raise InputConflict('optimizer supports at most eight pending steps')
            first = not stored
            self.manager.register_jobs([load, unload], self._start(), self.revision)
            # New work only. Never turn a replay, restart or late addition into a restart command.
            if self.auto_dispatch and first:
                self._first_order = True
        return {'outcome': 'accepted', 'mission_id': mission_id, 'job_id': job_id}

    def _pending(self):
        state = self.manager.state
        return state.steps.keys() - state.completed - {state.current}

    def _start(self):
        state = self.manager.state
        if state.current:
            return state.steps[state.current].waypoint_id
        waypoint = self.manager.last_waypoint()
        if waypoint is None:
            raise InputConflict('last confirmed waypoint unavailable')
        return waypoint

    def ready(self):
        return ((self.stop_available is None or self.stop_available())
                and self.manager.devices_ready() and self.manager.optimizer.service_is_ready()
                and self.navigation.dispatch_client.service_is_ready()
                and self.navigation.lookup_client.service_is_ready())

    def hold(self, mission_id):
        self.check_mission(mission_id)
        if not self.auto_dispatch or self.manager.mission_status == 'completed':
            raise InputConflict('control is not available for this mission')
        state = self.manager.state
        if not self._hold:
            self._operator_goal = state.nav_goal_id if not state.recovery_required else None
            self._hold = uuid4().hex
        self.authorized = False
        if self.manager.state.nav_goal_id and not self.manager.state.waiting:
            self.navigation.hold_goal()
        return {'outcome': 'accepted', 'hold_id': self._hold}

    def _hold_status(self):
        if not self._hold:
            return None
        state = self.manager.state
        # A cancellation request alone is insufficient. Use the matching fresh D lookup.
        confirmed = not state.nav_goal_id or state.waiting
        if not confirmed:
            report = self.navigation.last_report
            confirmed = (self.navigation.boundary.prepared_ticket() is not None or
                         (report is not None and report.lookup.nav_goal_id == state.nav_goal_id
                          and self.navigation.boundary.fresh_absence(report.lookup)))
        slots = self.manager.slot_status()
        clear = slots['dispatch_ready'] or (state.waiting and slots['handoff_ready'])
        separate_recovery = state.recovery_required and (
            not self._operator_goal or self._operator_goal != state.nav_goal_id
            or bool(self.navigation.bag_resume()))
        return {'hold_id': self._hold, 'confirmed': confirmed,
                'separate_recovery': separate_recovery,
                'can_release': confirmed and clear and self._dispatch_ready()}

    def release(self, mission_id, hold_id):
        self.check_mission(mission_id)
        if not self._hold or self._hold != hold_id:
            raise InputConflict('refresh current hold')
        status = self._hold_status()
        if not status['can_release']:
            raise RecoveryPending('stop confirmation, readiness or bag status pending')
        state = self.manager.state
        if status['separate_recovery'] or self.manager.mission_status == 'completed':
            # A late HOME arrival or a separate recovery only clears the operator hold.
            self._hold = None
            return {'outcome': 'accepted'}
        if state.recovery_required:
            report = self.navigation.last_report
            if (not report or report.lookup.nav_goal_id != state.nav_goal_id
                    or self.navigation.approve_retry(report.lookup, explicitly_approved=True) is None):
                raise RecoveryPending('stop evidence changed')
            self.authorized = True
            self._recovery_origin = None
        elif state.steps and not self._first_order:
            if self._authorize()['outcome'] != 'accepted':
                raise RecoveryPending('route or readiness pending')
        self._hold = None
        return {'outcome': 'accepted'}

    def run(self, mission_id):
        self.check_mission(mission_id)
        if self._hold:
            raise RecoveryPending('operator hold active')
        if self._owner is not None:
            return self._owner.run(self._authorize)
        return self._authorize()

    def _pause_for_readiness(self):
        # Service discovery recovering does not restore an operator grant.
        if self.authorized and self.manager.state.current:
            self._recovery_origin = 'readiness_lost'
        self.authorized = False

    def _authorize(self):
        state = self.manager.state
        reason = ''
        if state.recovery_required:
            raise RecoveryPending('external step reconciliation required')
        if self.manager.mission_status == 'completed' or not state.steps:
            reason = 'mission is complete or empty'
        elif not self.manager.devices_ready():
            self._pause_for_readiness()
            reason = 'hardware or navigation readiness missing'
        elif not self.ready():
            self._pause_for_readiness()
            reason = 'C or D service is unavailable'
        elif not state.waiting and not self.manager.payload_ready():
            reason = 'check both bag sensors before dispatch'
        elif self.authorized:
            return {'outcome': 'accepted', 'reason': 'already authorized'}
        elif self._pending() != set(state.order) and self.manager.candidate is None:
            # A crash or failed optimization can leave an older, partial route.
            if self.manager.request is None:
                self.manager.request_plan(self._start(), self.revision)
            reason = 'waiting for an approved plan'
        elif (self._has_snapshot and not state.waiting and self.manager.candidate is None
              and not self.manager.active_route_reachable()):
            reason = 'no directed path for the route including HOME'
        else:
            # Readiness may have expired while persisting the UUID. A fresh run
            # can release only the exact ticket still held locally before send.
            self._approved_ticket = (self.navigation.boundary.prepared_ticket()
                                     if isinstance(self.navigation, NavigationServices) else None)
            if state.waiting and state.slot_jobs is not None:
                self.manager.unloading.reset()
            self.authorized = True
            self._recovery_origin = None
        return {'outcome': 'rejected' if reason else 'accepted', 'reason': reason}

    def _dispatch_ready(self):
        return self.ready() and (self._owner is None or self._owner.can_advance())

    def bag_resume(self):
        if self._hold or not self.manager.state.recovery_required or not isinstance(self.navigation, NavigationServices):
            return None
        status = self.navigation.bag_resume()
        if status:
            status['ready'] = status['ready'] and self._dispatch_ready()
        return status

    def resume(self, mission_id, attempt_id):
        self.check_mission(mission_id)
        if self._owner is not None and not self._owner.held():
            raise RecoveryPending('logistics ownership not confirmed')
        goal = self.manager.current_goal()
        if goal is None or goal.attempt_id != attempt_id:
            raise InputConflict('refresh the current attempt before resuming')
        status = self.bag_resume()
        if not status or not status['ready']:
            raise RecoveryPending('bag restoration or stop confirmation pending')
        # The persisted replacement attempt consumes the approval, including on ACK loss.
        retry = self.navigation.approve_retry(
            self.navigation.last_report.lookup, explicitly_approved=True)
        if retry is None:
            raise RecoveryPending('stop evidence changed')
        self.authorized = True
        self._recovery_origin = None
        return {'outcome': 'accepted', 'attempt_id': retry.attempt_id}

    def advance(self):
        if self._owner is not None:
            try:
                if self.manager.mission_status == 'completed':
                    self.authorized = False
                    self._owner.complete()
                    return
                if not self._owner.held():
                    self.authorized = False
                    return
            except sqlite3.Error as error:
                self.authorized = False
                self.manager.get_logger().error(f'Could not verify logistics ownership: {error}')
                return
        state = self.manager.state
        if state.recovery_required:
            self.authorized = False
            self._recovery_origin = self._recovery_origin or 'review_required'
            now = monotonic()
            if (state.nav_goal_id and now >= self.next_recovery_lookup
                    and self.navigation.lookup_client.service_is_ready()):
                self.next_recovery_lookup = now + RECOVERY_LOOKUP_INTERVAL_SEC
                self.navigation.lookup()
            return
        if self._hold:
            return
        if self._first_order and self.manager.plan_status in ('rejected', 'failed', 'timeout'):
            self._first_order = False
        if (self._first_order and self._recovery_origin is None and not self.authorized
                and not state.current and not state.completed and not state.nav_goal_id
                and self.manager.plan_status == 'applied' and self._pending() == set(state.order)
                and self._dispatch_ready() and self.manager.payload_ready()):
            self._authorize()
        if not self.authorized:
            return
        self._first_order = False
        if self.manager.mission_status == 'completed' or not self._dispatch_ready():
            self._pause_for_readiness()
            return
        if state.waiting and state.slot_jobs is not None:
            try:
                self.manager.unloading_alert(self.manager.slot_status(), record=True)
            except sqlite3.Error as error:
                self.manager.get_logger().error(f'Could not record unloading reminder: {error}',
                                                throttle_duration_sec=5.0)
            return
        if state.waiting or not self.manager.payload_ready():
            return
        if state.nav_goal_id:
            ticket, self._approved_ticket = self._approved_ticket, None
            if ticket is not None and not self.navigation.dispatch(ticket.goal, prepared=ticket):
                self.authorized = False
            return
        if not state.current and self._pending() != set(state.order):
            if self.manager.request is None:
                self.authorized = False
            return
        # The step and its UUID must both be durable before sending to D.
        try:
            goal = self.manager.current_goal() or self.manager.claim_next_goal()
            if goal is None:
                if self._has_snapshot and self.manager.plan_status == 'rejected':
                    self.authorized = False
                return
            # Readiness and ownership may change during either SQLite commit.
            if not self._dispatch_ready():
                self.authorized = False
            elif isinstance(self.navigation, NavigationServices):
                ticket = self.navigation.boundary.prepare_dispatch(goal)
                if (ticket is None or not self._dispatch_ready()
                        or not self.navigation.dispatch(goal, prepared=ticket)):
                    self.authorized = False
            elif self.navigation.dispatch(goal) is False:
                self.authorized = False
        except sqlite3.Error as error:
            # A timer must not retry the operation when storage comes back.
            self.authorized = False
            self.manager.get_logger().error(f'Could not persist dispatch: {error}')

    def _ownership_review(self):
        if self._owner is None:
            return False
        if not (self.authorized or self.manager.state.waiting or self.commands.logistics_claim()):
            return False
        if self._owner.can_advance():
            return False
        self.authorized = False
        return True

    def _handoff_requires_run(self):
        state = self.manager.state
        return self._recovery_origin is not None and state.waiting and not state.recovery_required

    def handoff(self, mission_id, step_id, event_id):
        self.check_mission(mission_id)
        if event_id not in self.manager.state.handoff_results:
            if self._hold:
                raise RecoveryPending('operator hold active')
            if self._ownership_review():
                raise RecoveryPending('logistics ownership or readiness requires review')
            if self.authorized and self.manager.state.waiting and not self.ready():
                self._pause_for_readiness()
            if self._handoff_requires_run():
                raise RecoveryPending('operator run approval required for the restored handoff')
        return {'outcome': self.manager.handoff(event_id, mission_id, step_id)}

    def snapshot(self):
        manager = self.manager
        state = manager.state
        goal = manager.current_goal()
        review = self._ownership_review()
        recovery_reason = None
        if state.recovery_required:
            recovery_reason = self._recovery_origin or 'review_required'
        elif review:
            recovery_reason = 'readiness_lost'
        slots = manager.slot_status() if state.slot_jobs is not None else None
        if review and slots is not None:
            slots = dict(slots, observed_after_arrival=False, handoff_ready=False, dispatch_ready=False)
        ready = not review and self.ready()
        if state.waiting and not ready:
            self._pause_for_readiness()
        alert = (manager.unloading_alert(slots) if slots and ready and self.authorized
                 and not self._handoff_requires_run() else None)
        steps = [{
            'job_id': step.job_id, 'step_id': step.step_id, 'waypoint_id': step.waypoint_id,
            'kind': 'PICKUP' if step.kind == TaskStep.PICKUP else 'DROPOFF',
            'prerequisite_ids': list(step.prerequisite_ids), 'status': manager.step_status(step.step_id),
        } for step in state.steps.values()]
        position = self._position
        return {
            **({'robot': position[1]} if position and 0 <= monotonic() - position[0] < 1 else {}),
            **({'unloading_alert': alert} if alert else {}),
            **({'bag_slots': slots} if slots is not None else {}),
            'bag_resume': self.bag_resume(),
            'source': 'SIM', 'mission_id': state.mission_id,
            'auto_dispatch': self.auto_dispatch, 'control_hold': self._hold_status(),
            'dispatch_pending': self._first_order,
            'mission_status': 'recovery_required' if review else manager.mission_status,
            'plan_status': manager.plan_status, 'cost_revision': self.revision,
            'active_version': state.active_version, 'recovery_required': review or state.recovery_required,
            'recovery_reason': recovery_reason,
            'run_authorized': self.authorized and manager.mission_status not in ('completed', 'recovery_required'),
            'ready': ready, 'current_goal': asdict(goal) if goal else None,
            'waiting_confirmation': state.waiting and not state.recovery_required and not review,
            'handoff_requires_run': not review and self._handoff_requires_run(),
            'steps': steps, 'order': state.order,
            'jobs': [{'job_id': job, 'status': manager.job_status(job)}
                     for job in dict.fromkeys(s['job_id'] for s in steps)],
        }


def make_app(bridge):
    from importlib.resources import files

    if bridge.commands is None:
        app = web.Application(client_max_size=16 * 1024)
    else:
        from mission_manager.navigation_http import make_app as navigation_app
        app = navigation_app(bridge.commands)

    async def snapshot(request):
        return web.json_response(bridge.snapshot())

    app.router.add_get('/v1/state', snapshot)
    page = files('mission_manager').joinpath('monitor.html').read_text(encoding='utf-8')

    async def monitor(request):
        return web.Response(text=page, content_type='text/html',
                            headers={'Cache-Control': 'no-store', 'X-Frame-Options': 'DENY'})

    app.router.add_get('/monitor', monitor)

    def post(path, action, fields):
        async def handle(request):
            if request.content_type != 'application/json':
                return web.json_response({'error': 'expected application/json'}, status=415)
            try:
                body = await request.json()
                if (not isinstance(body, dict) or set(body) != set(fields)
                        or not all(isinstance(v, str) and v.strip() for v in body.values())):
                    raise ValueError('required string fields: ' + ', '.join(fields))
                return web.json_response(action(**body))
            except RecoveryPending as exc:
                return web.json_response({'error': 'recovery_pending', 'reason': str(exc)}, status=409)
            except InputConflict as exc:
                return web.json_response({'error': 'conflict', 'reason': str(exc)}, status=409)
            except ValueError as exc:
                return web.json_response({'error': 'invalid_input', 'reason': str(exc)}, status=422)
            except sqlite3.Error:
                return web.json_response({'error': 'unconfirmed'}, status=503)
        app.router.add_post(path, handle)

    post('/v1/jobs', bridge.register, ('mission_id', 'job_id', 'pickup', 'dropoff'))
    post('/v1/run', bridge.run, ('mission_id',))
    post('/v1/hold', bridge.hold, ('mission_id',))
    post('/v1/release', bridge.release, ('mission_id', 'hold_id'))
    post('/v1/resume', bridge.resume, ('mission_id', 'attempt_id'))
    post('/v1/handoffs', bridge.handoff, ('mission_id', 'step_id', 'event_id'))
    return app


async def serve(manager, snapshot_path, port, *, sim_bag_stop=False):
    revision, waypoints, costs = load_snapshot(snapshot_path)
    stop = available = None
    if sim_bag_stop:
        from unique_identifier_msgs.msg import UUID
        pub = manager.create_publisher(UUID, '/airport_sim/stop_bag_goal', 1)

        def stop(gid):
            pub.publish(UUID(uuid=list(bytes.fromhex(gid))))

        def available():
            return pub.get_subscription_count() == 1

    bridge = WebMission(manager, NavigationServices(manager, request_stop=stop),
                        revision, waypoints, stop_available=available, costs=costs,
                        auto_dispatch=sim_bag_stop)
    if sim_bag_stop:
        # Display-only, isolated public airport SIM. Never use world truth for navigation.
        from math import isfinite
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data

        def observe_position(msg):
            pos = msg.pose.pose.position
            if msg.header.frame_id == 'world' and isfinite(pos.x) and isfinite(pos.y):
                bridge._position = (monotonic(), {'x': pos.x, 'y': pos.y})

        manager.create_subscription(Odometry, '/airport/world_odom', observe_position,
                                    qos_profile_sensor_data)
    executor = SingleThreadedExecutor(context=manager.context)
    executor.add_node(manager)
    manager.create_timer(0.1, bridge.advance)
    runner = web.AppRunner(make_app(bridge))
    try:
        await runner.setup()
        await web.TCPSite(runner, '127.0.0.1', port).start()
        manager.get_logger().info(f'A web gateway listening on 127.0.0.1:{port}')
        # ROS callbacks and HTTP mutations both execute on the SQLite owner thread.
        while manager.context.ok():
            executor.spin_once(timeout_sec=0.0)
            await asyncio.sleep(0.005)
    finally:
        await runner.cleanup()
        executor.shutdown()


def main(args=None):
    argv = sys.argv if args is None else ['mission_web_gateway', *args]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cost-snapshot', required=True)
    parser.add_argument('--sim-bag-stop', action='store_true')
    parser.add_argument('--port', type=int, default=8765)
    options = parser.parse_args(remove_ros_args(argv)[1:])
    if not dedicated_local_domain():
        parser.error('SIM requires LOCALHOST, a dedicated domain (not 0 or 3) and no external ROS_STATIC_PEERS')
    rclpy.init(args=argv)
    manager = None
    try:
        manager = MissionManager()
        if not manager.get_parameter('use_sim_time').value:
            parser.error('the airport gateway requires use_sim_time:=true')
        if options.sim_bag_stop and (manager.state.slot_jobs is None
                                     or not manager.get_parameter('bag_slot_topic').value):
            parser.error('SIM stop requires a dedicated domain and monitored bag_slot_topic')
        asyncio.run(serve(manager, options.cost_snapshot, options.port,
                          sim_bag_stop=options.sim_bag_stop))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if manager is not None:
            manager.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
