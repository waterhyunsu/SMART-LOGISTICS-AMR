"""A-1 loopback fixture. Run from the repo root with

PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 \
  experiments/classroom_prep/operator/combined_mock.py --database /tmp/test.sqlite

Use one fresh, dedicated DB per trial. Logistics simulation is volatile; an
interrupted run leaves its durable ownership blocked until offline review.
"""
import argparse
import asyncio
from contextlib import suppress
import json
import logging
from pathlib import Path

from aiohttp import web

from app.mission_client import MissionInputError, MissionRecoveryPending, job_steps
from app.mock_mission import MockMissionManager
from mission_manager.navigation_commands import NavigationError
from mission_manager.navigation_mock import create_app as navigation_app
from mission_manager.robot_owner import LogisticsOwner


WAYPOINTS = Path(__file__).resolve().parents[3] / 'web_control/config/waypoints.json'
LOGISTICS = web.AppKey('logistics', MockMissionManager)


def _fields(pairs):
    values = dict(pairs)
    if len(values) != len(pairs):
        raise ValueError('duplicate key')
    return values


def create_app(database, scenario='arrive', *, interval=1.0, speed_scale=4.0):
    return navigation_app(database, scenario, interval=interval,
                          configure=logistics_routes(speed_scale))


def logistics_routes(speed_scale=4.0, *, points=None):
    """Install logistics endpoints on the selected A ledger, never a second owner."""
    waypoints = points or {w['id']: w for w in json.loads(
        WAYPOINTS.read_text(encoding='utf-8'))['waypoints']}
    # Only the guarded loop below may tick. Never start the independent E runner.
    mock = MockMissionManager(waypoints, speed_scale=speed_scale, auto_run=False, bag_sensors=True)

    def configure(app, commands, motion, targets):
        app[LOGISTICS] = mock
        owner = LogisticsOwner(commands, mock.mission_id)
        if points is None:
            # The ROS-free fixture gets its HOME from the logistics display file.
            home = waypoints['HOME']
            targets['HOME'] = motion.pose = (home['x'], home['y'], home.get('yaw', 0.))

        def allowed(target):
            # Only the in-process sensor snapshot is trusted. An exact synthetic
            # stop comparison here is not an AMCL tolerance for field use.
            if (not mock.bag_sensors or mock.slot_alarm or any(mock.slot_jobs)
                    or len(mock.occupied) != 2
                    or not all(v is False for v in mock.occupied)):
                return False
            return target is None or (
                target in targets and motion.pose[:2] != targets[target][:2])

        commands.bind_no_load(allowed)

        def position(pose):
            xy = pose['x_m'], pose['y_m']
            at = next((key for key, p in targets.items() if p[:2] == xy), None)
            return dict(x=xy[0], y=xy[1], at=at, moving_to=None)

        recovery_reason = None

        def hold(reason='review_required'):
            nonlocal recovery_reason
            # A later failed tick must not overwrite the first observed cause.
            recovery_reason = recovery_reason or reason
            mock.run_authorized = False
            mock.recovery_required = True
            mock.ready = False

        # The simulator is volatile. A new mission cannot inherit either the
        # interrupted run's approval or knowledge of its last physical pose.
        interrupted = commands.logistics_claim() is not None
        if interrupted:
            hold('restart')

        def check_run():
            if mock.run_authorized and not owner.can_advance():
                hold('readiness_lost')
            return mock.run_authorized

        def finish():
            if mock.run_authorized and mock.mission_status == 'completed':
                mock.run_authorized = False
                try:
                    if not owner.complete():
                        hold()
                except Exception:
                    # The final HOME handoff also calls finish outside tick().
                    hold()
                    raise

        async def tick():
            while True:
                await asyncio.sleep(.05)
                try:
                    if not check_run():
                        continue
                    mock.tick()
                    # Only the current owner writes. Never refresh the separate
                    # timestamp of synthetic odometry from a logistics tick.
                    motion.pose = (mock.robot['x'], mock.robot['y'], 0.)
                    finish()
                except Exception:
                    # Do not let a failed tick drop ownership or retry a dispatch.
                    hold()
                    logging.getLogger(__name__).exception('MOCK logistics requires review')

        async def simulation(app):
            task = asyncio.create_task(tick())
            try:
                yield
            finally:
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task

        app.cleanup_ctx.append(simulation)

        async def state(request):
            check_run()
            data = await mock.snapshot()
            data['recovery_reason'] = recovery_reason
            context = commands.context()
            pose = context['current_pose']
            if interrupted or pose is None:
                data.pop('robot', None)
            elif not mock.run_authorized and not mock.recovery_required:
                data['robot'] = position(pose)
                if context['active_command_id']:
                    data['robot']['at'] = None
            if mock.recovery_required:
                data['waiting_confirmation'] = False
                data['bag_slots']['handoff_ready'] = False
                data['bag_slots']['dispatch_ready'] = False
            elif not mock.run_authorized:
                data['ready'] = data['ready'] and context['ready']
                # A navigation review blocks motion without changing the logistics mission.
                data['recovery_reason'] = context.get('recovery_reason')
            return web.json_response(data, headers={'Cache-Control': 'no-store'})

        def register(job_id, pickup, dropoff):
            if pickup == dropoff or not {pickup, dropoff} <= waypoints.keys():
                raise NavigationError(422, 'invalid_waypoint')
            steps = job_steps(job_id, pickup, dropoff)
            if steps[0]['step_id'] in mock.steps:
                if any(mock.steps.get(s['step_id']) != s for s in steps):
                    raise NavigationError(409, 'job_id_conflict')
            else:
                # An order queued by E during an outage is still new to this
                # mission. Only identical, already registered jobs can replay.
                check_run()
                if mock.recovery_required:
                    raise MissionRecoveryPending('logistics recovery required')
                mock._register_jobs(steps, 'HOME', 'mock-table')
            return dict(outcome='accepted', mission_id=mock.mission_id, job_id=job_id)

        def run():
            check_run()
            if mock.recovery_required:
                return {'outcome': 'rejected', 'reason': 'owner_busy'}
            def start():
                x, y = motion.pose[:2]
                mock.robot = dict(x=x, y=y)
                mock.at_wp = next((k for k, p in waypoints.items()
                                   if (p['x'], p['y']) == (x, y)), None)
                return mock._request_mission_run(mock.mission_id)

            result = owner.run(start)
            if not mock.run_authorized and owner.held():
                hold()
            return result

        def handoff(event_id, step_id):
            check_run()
            outcome = mock._handoff(event_id, mock.mission_id, step_id)
            finish()
            return {'outcome': outcome}

        def post(path, fields, action):
            async def handle(request):
                try:
                    if request.content_type != 'application/json':
                        raise ValueError('expected JSON')
                    data = json.loads((await request.read()).decode('utf-8'), object_pairs_hook=_fields)
                    if (not isinstance(data, dict) or set(data) != fields | {'mission_id'}
                            or not all(isinstance(v, str) and v.strip() for v in data.values())):
                        raise ValueError('invalid fields')
                    if data.pop('mission_id') != mock.mission_id:
                        raise NavigationError(409, 'mission_id_conflict')
                    return web.json_response(action(**data), headers={'Cache-Control': 'no-store'})
                except (MissionInputError, ValueError, RecursionError) as exc:
                    raise NavigationError(422, 'invalid_request') from exc
                except MissionRecoveryPending:
                    return web.json_response({'error': 'recovery_pending'}, status=409)
            app.router.add_post(path, handle)

        app.router.add_get('/v1/state', state, allow_head=False)
        post('/v1/jobs', {'job_id', 'pickup', 'dropoff'}, register)
        post('/v1/run', set(), run)
        post('/v1/handoffs', {'event_id', 'step_id'}, handoff)

    return configure


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--database', required=True)
    parser.add_argument('--scenario', choices=['arrive', 'hold', 'obstacle', 'not-ready', 'busy'],
                        default='arrive')
    parser.add_argument('--port', type=int, default=18766)
    args = parser.parse_args()
    web.run_app(create_app(args.database, args.scenario), host='127.0.0.1', port=args.port)
