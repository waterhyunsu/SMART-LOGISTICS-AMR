"""Authenticated loopback session. Preview only unless a trusted owner is supplied."""
from contextlib import contextmanager
from dataclasses import dataclass
import json
import math
import re
import secrets
import socket
import threading
import time

from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
import uvicorn


@dataclass(frozen=True)
class Preview:
    request_id: str
    destination: str


class FieldSession:
    """One ROS consumer. Only one pair of ComputePathToPose requests may be outstanding."""

    def __init__(self, clock=time.monotonic, *, five_points=False):
        if type(five_points) is not bool:
            raise ValueError('expected explicit preview mode')
        self._targets = ('S1', 'S2', 'G1', 'G2') if five_points else ('S1', 'S2')
        self._clock = clock
        self._lock = threading.Lock()
        self._seen = None
        self._scan = self._near = 0
        self._pending = self._active = None
        self._result = None
        self._ready = False

    def _fresh(self):
        return self._seen is not None and 0 <= self._clock() - self._seen < .5

    def _invalidate(self):
        self._pending = self._active = self._result = None
        self._ready = False

    def observe(self, scans, near, planner_ready):
        """Called only on a newly accepted scan. near counts frames with close returns."""
        with self._lock:
            if not self._fresh():
                self._invalidate()
            if not (self._scan < scans and self._near <= near <= scans
                    and near - self._near <= scans - self._scan):
                self._invalidate()
                self._seen = None
                raise ValueError('non-monotonic frame counter')
            self._seen = self._clock()
            self._scan, self._near = scans, near
            self._ready = planner_ready is True
            if not self._ready:
                self._invalidate()

    def status(self):
        with self._lock:
            fresh = self._fresh()
            if not fresh:
                self._invalidate()
            return dict(mode='REAL', motion_authorized=False, source_fresh=fresh,
                        preview_ready=self._ready, scans=self._scan, near_frames=self._near,
                        preview_busy=bool(self._active or self._pending),
                        last_preview=self._result, temporary_targets=list(self._targets))

    def request(self, target):
        with self._lock:
            if target not in self._targets:
                raise ValueError('unknown preview target')
            if not self._fresh() or not self._ready or self._active or self._pending:
                return None
            self._pending = Preview(secrets.token_hex(16), target)
            self._result = None
            return self._pending

    def take(self):
        with self._lock:
            if not self._fresh():
                self._invalidate()
            if self._pending is None:
                return None
            self._active, self._pending = self._pending, None
            return self._active

    def finish(self, job, outbound_m, return_m):
        with self._lock:
            if not self._fresh():
                self._invalidate()
            if job is None or self._active != job:
                return False
            self._active = None
            if not all(math.isfinite(v) and v > 0 for v in (outbound_m, return_m)):
                return False
            self._result = dict(request_id=job.request_id, destination=job.destination,
                                outbound_plan_m=outbound_m, return_plan_m=return_m)
            return True


_COMMANDS = '/v1/navigation/commands'
_ERRORS = {404: 'not_found', 409: 'conflict', 422: 'invalid_input', 503: 'unconfirmed'}


def _reject(status=422, reason='invalid_request'):
    return JSONResponse({'error': _ERRORS[status], 'reason': reason}, status)


def _unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError('duplicate JSON field')
    return obj


def _navigation_routes(app, navigation):
    # Preview deployments need neither the mission package nor a ROS runtime.
    from mission_manager.navigation_commands import (
        NavigationError, validate_command, validate_command_id,
    )

    @app.exception_handler(NavigationError)
    async def navigation_error(request, exc):
        return _reject(exc.status, exc.reason)

    @app.get('/v1/navigation/context')
    async def context():
        return JSONResponse(navigation.context())

    @app.post(_COMMANDS)
    async def submit(request: Request):
        types = request.headers.getlist('content-type')
        if len(types) != 1 or not re.fullmatch(
                r'application/json(?:\s*;\s*charset\s*=\s*(?:utf-8|"utf-8"))?',
                types[0], re.ASCII | re.I):
            return _reject()
        try:
            data = (await request.body()).decode('utf-8')
            body = json.loads(data, object_pairs_hook=_unique)
        except (ValueError, RecursionError):
            return _reject()
        if not isinstance(body, dict) or body.keys() != {'command_id', 'waypoint_id', 'map_revision'}:
            return _reject()
        validate_command(**body)
        return JSONResponse(navigation.submit(
            body['command_id'], body['waypoint_id'], body['map_revision']))

    @app.get(_COMMANDS + '/{command_id}')
    async def get(command_id: str):
        return JSONResponse(navigation.get(validate_command_id(command_id)))

    @app.post(_COMMANDS + '/{command_id}/cancel')
    async def cancel(command_id: str):
        return JSONResponse(navigation.cancel(validate_command_id(command_id)))


def _app(session, token, *, navigation=None):
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None, redirect_slashes=False)
    if navigation is not None:
        if session.status()['preview_busy']:
            raise RuntimeError('cannot switch a live preview to navigation')
        _navigation_routes(app, navigation)

    @app.middleware('http')
    async def check(request: Request, next_handler):
        auth = request.headers.getlist('authorization')
        if len(auth) != 1 or not secrets.compare_digest(auth[0].encode(), b'Bearer ' + token.encode()):
            response = JSONResponse({'error': 'unauthorized'}, 401)
        else:
            path = request.scope['path']
            command = navigation is not None and request.method == 'POST' and path == _COMMANDS
            lengths = request.headers.getlist('content-length')
            invalid_length = (
                len(lengths) != 1 or not re.fullmatch(r'[1-9][0-9]{0,6}', lengths[0])
                or int(lengths[0]) > 1024 * 1024
            ) if command else lengths not in ([], ['0'])
            if (request.scope.get('query_string') or 'transfer-encoding' in request.headers
                    or 'content-encoding' in request.headers or invalid_length):
                response = _reject() if navigation is not None else JSONResponse(
                    {'error': 'unexpected_input'}, 422)
            elif navigation is not None and b'%2f' in request.scope.get('raw_path', b'').lower():
                # Do not let an encoded slash inside an ID become a cancel route.
                response = _reject(422, 'invalid_id')
            else:
                try:
                    response = await next_handler(request)
                except Exception:
                    # No storage errors, tokens, request bodies or poses in HTTP logs.
                    response = _reject(503, 'result_unknown')
        response.headers['Cache-Control'] = 'no-store'
        return response

    @app.get('/v1/field/status')
    async def status():
        snapshot = session.status()
        if navigation is not None:
            snapshot.update(mode=navigation.mode, preview_ready=False,
                            temporary_targets=[])
        return snapshot

    @app.post('/v1/field/preview/{target}', status_code=202)
    async def preview(target: str):
        if navigation is not None:
            return JSONResponse({'error': 'preview_unavailable'}, 409)
        try:
            job = session.request(target)
        except ValueError:
            return JSONResponse({'error': 'unknown_preview_target'}, 422)
        if job is None:
            return JSONResponse({'error': 'preview_unavailable'}, 409)
        return dict(request_id=job.request_id, destination=job.destination,
                    mode='REAL', motion_authorized=False)

    return app


@contextmanager
def serve(session, *, navigation=None):
    """Allocate an ephemeral loopback port and token. No long-running daemon."""
    token = secrets.token_hex(32)
    with socket.socket() as sock:
        # Linux inherits this on accept. With pre-bound sockets an HTTP
        # header and its short JSON body can otherwise wait for a delayed ACK.
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.bind(('127.0.0.1', 0))
        config = uvicorn.Config(_app(session, token, navigation=navigation),
                                access_log=False, log_level='error',
                                proxy_headers=False, ws='none', lifespan='off')
        server = uvicorn.Server(config)
        thread = threading.Thread(target=server.run, kwargs={'sockets': [sock]}, daemon=True)
        thread.start()
        try:
            deadline = time.monotonic() + 5
            while not server.started:
                if not thread.is_alive() or time.monotonic() >= deadline:
                    raise RuntimeError('preview server startup failed')
                time.sleep(.01)
            yield sock.getsockname()[1], token
        finally:
            server.should_exit = True
            thread.join(timeout=5)
            if thread.is_alive():
                raise RuntimeError('preview server did not stop')
