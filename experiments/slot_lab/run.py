"""Loopback-only A/E test bench. No Nav2, D client, or motor I/O."""
import argparse
import asyncio
from contextlib import ExitStack
from functools import partial
import os
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory
from time import monotonic
from uuid import uuid4
from zipfile import ZipFile

from aiohttp import web
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from starlette.responses import FileResponse, JSONResponse, RedirectResponse
from starlette.routing import Mount, Route
import uvicorn

from logistics_msgs.srv import OptimizeRoute
from mission_manager.node import MissionManager, NavigationObservation
from mission_manager.slot_input import BeamPair, SAMPLE_SEC
from mission_manager.web_gateway import WebMission, make_app
from route_optimizer.cost_snapshot import load_snapshot
from route_optimizer.node import optimize_route

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
HOST = '127.0.0.1'


class MockDrive:
    """Only this local object receives goals. Never construct a ROS navigation client."""

    def __init__(self, manager):
        self.manager = manager
        self.dispatch_client = self.lookup_client = self
        self.pending = None

    def service_is_ready(self):
        return True

    def dispatch(self, goal):
        uid = uuid4().hex
        self.manager.state.bind_nav_goal(goal.attempt_id, uid)
        self.pending = (goal, uid, monotonic() + 2)
        print('MOCK goal', goal.waypoint_id, uid, flush=True)

    def tick(self):
        if self.pending and monotonic() >= self.pending[2]:
            goal, uid, _ = self.pending
            self.pending = None
            self.manager.handle_navigation_observation(goal, NavigationObservation.ARRIVED, uid)


class LabMission(WebMission):
    def snapshot(self):
        return {**super().snapshot(), 'source': 'MOCK'}


def create_web(url, virtual):
    # Use the real E HTTP adapter and web routes, with an in-memory event DB.
    os.environ['WEB_CONTROL_NO_APP'] = '1'
    sys.path.insert(0, str(ROOT / 'web_control'))
    from app.http_mission import HttpMissionClient
    from app.main import create_app

    app = create_app(':memory:', client=HttpMissionClient(url), run_mode='SIM')

    async def panel(request):
        return FileResponse(HERE / 'index.html')

    async def monitor(request):
        return RedirectResponse(url + '/monitor')

    async def inputs(request):
        if request.method == 'POST':
            if virtual is None:
                return JSONResponse({'error': 'read-only sensor input'}, status_code=403)
            if request.headers.get('content-type') != 'application/json':
                return JSONResponse({}, status_code=415)
            try:
                values = await request.json()
            except ValueError:
                values = None
            if (not isinstance(values, dict) or set(values) != {'slot', 'occupied'}
                    or type(values['slot']) is not int or values['slot'] not in (1, 2)
                    or (values['occupied'] is not None and type(values['occupied']) is not bool)):
                return JSONResponse({}, status_code=422)
            # A second browser with an older snapshot must not change the other slot.
            virtual[values['slot'] - 1] = values['occupied']
        return JSONResponse({'virtual': virtual})

    # E mounts its static site at /. Register these test-only routes before it.
    app.router.routes.insert(0, Mount('/lab', routes=[
        Route('/', panel), Route('/monitor', monitor), Route('/inputs', inputs, methods=['GET', 'POST'])]))
    return app


async def serve(args, stack, node):
    folder = Path(stack.enter_context(TemporaryDirectory()))
    snapshot = folder / 'cost_snapshot.json'
    with ZipFile(ROOT / 'experiments/airport_sim/results/measurement_inputs.zip') as archive:
        snapshot.write_bytes(archive.read(snapshot.name))
    revision, ids, costs = load_snapshot(snapshot)
    node.create_service(OptimizeRoute, 'optimize_route', partial(
        optimize_route, costs=costs, cost_revision=revision, waypoint_ids=ids, max_payload_bags=2))
    drive = MockDrive(node)
    bridge = LabMission(node, drive, revision, ids)
    pins = BeamPair(stack) if args.gpio else None
    virtual = None if pins or args.ros_input else [False, False]

    def update():
        if not args.ros_input:
            node.observe_slots(*(pins.read() if pins else virtual))
        drive.tick()
        bridge.advance()

    node.create_timer(SAMPLE_SEC, update)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stack.callback(executor.shutdown)
    runner = web.AppRunner(make_app(bridge))
    await runner.setup()
    try:
        sock = stack.enter_context(socket.socket())
        sock.bind((HOST, 0))
        url = f'http://{HOST}:{sock.getsockname()[1]}'
        await web.SockSite(runner, sock).start()
        app = create_web(url, virtual)
        server = uvicorn.Server(uvicorn.Config(app, host=HOST, port=args.port, access_log=False))
        print(f'MOCK · http://{HOST}:{args.port}/lab/', flush=True)
        task = asyncio.create_task(server.serve())
        try:
            while not task.done():
                executor.spin_once(timeout_sec=0)
                await asyncio.sleep(0.005)
        finally:
            server.should_exit = True
            await task
    finally:
        await runner.cleanup()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8012)
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument('--ros-input', action='store_true', help='subscribe to /bag_slots, mock drive only')
    inputs.add_argument('--gpio', action='store_true', help='real local receivers, mock drive only')
    args = parser.parse_args()
    if args.ros_input:
        if os.getenv('ROS_DOMAIN_ID') in (None, '', '0', '3'):
            parser.error('Use a dedicated sensor test domain')
    else:
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'OFF'
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        with ExitStack() as stack:
            node = MissionManager(namespace='/lab_' + uuid4().hex, parameter_overrides=[
                Parameter('bag_slot_topic', value='/bag_slots' if args.ros_input else ''),
                Parameter('monitor_bag_slots', value=True), Parameter('max_payload_bags', value=2)])
            stack.callback(node.destroy_node)
            asyncio.run(serve(args, stack, node))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
