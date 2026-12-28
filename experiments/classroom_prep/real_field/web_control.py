"""Private operator session. Only a local, explicit A call can grant a prepared request."""
import asyncio
from contextlib import asynccontextmanager, contextmanager
from dataclasses import asdict, dataclass
import fcntl
from importlib import import_module
import json
import os
from pathlib import Path
import re
import secrets
import socket
import sqlite3
import threading
import time
from uuid import uuid4

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse
import httpx
import uvicorn

from .control_transport import FieldTransport
from .server import _unique


_STATES = {'ACCEPTED', 'NAVIGATING', 'WAITING_OBSTACLE', 'CANCELING', 'ARRIVED',
           'FAILED', 'CANCELED', 'REVIEW', 'CLOSED_UNCONFIRMED'}
_STOPS = {'S1', 'S2', 'G1', 'G2', 'HOME'}
_ID = r'[A-Za-z0-9_-]{1,64}'


@dataclass(frozen=True)
class Proposal:
    command_id: str
    waypoint_id: str
    map_revision: str


@asynccontextmanager
async def _link(port, token, mode, revision, database, e_navigation):
    """Optionally run E's actual four routes in process. Never expose the rest of E's app."""
    transport = FieldTransport(port, token, mode=mode, revision=revision)
    if e_navigation is None:
        async with httpx.AsyncClient(base_url=transport.base_url + '/v1/navigation/',
                                     transport=transport, trust_env=False) as client:
            yield client
        return
    # An incompatible E module must never silently switch to another upstream.
    db = import_module('.db', e_navigation.__package__).Database(database)
    remote = e_navigation.HttpNavigationClient(transport.base_url, transport=transport)
    try:
        routes = FastAPI()
        e_navigation.register_navigation(routes, db, Path('.'), client=remote, nav_mode='A')
        if routes.state.nav is not remote:
            raise RuntimeError('wrong E navigation client')
        async with httpx.AsyncClient(base_url='http://e.internal/api/nav/',
                                     transport=httpx.ASGITransport(app=routes),
                                     trust_env=False) as client:
            yield client
    finally:
        await remote.stop()
        db.close()


def _require(ok, code=409):
    if not ok:
        raise HTTPException(code, 'result_unknown' if code == 503 else 'not_available')


class FieldConsole:
    """One journal per mode and revision. No worker automatically submits a proposal."""

    def __init__(self, port, token, *, mode, revision, database, e_navigation=None):
        if (mode not in ('BENCH', 'REAL') or not isinstance(revision, str) or not revision.strip()
                or str(database) in ('', ':memory:')):
            raise ValueError('durable field session required')
        self._link = (port, token, mode, revision, Path(database), e_navigation)
        self.mode, self.revision = mode, revision
        self._lock = threading.Lock()
        self._grant = self._loop = self._db = None

    def __enter__(self):
        path = self._link[4]
        fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        self._file = os.fdopen(fd, 'r+b')
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._db = sqlite3.connect(path, check_same_thread=False, timeout=.25)
            self._db.row_factory = sqlite3.Row
            with self._db as db:
                names = {row[0] for row in db.execute(
                    "SELECT name FROM sqlite_schema WHERE type='table' AND name NOT GLOB 'sqlite_*'")}
                if names:
                    if (not {'field_session', 'field_intents'} <= names or
                            [tuple(row) for row in db.execute('SELECT * FROM field_session')]
                            != [(self.mode, self.revision)]):
                        raise ValueError('different field journal identity')
                else:
                    db.execute('BEGIN IMMEDIATE')
                    db.execute('CREATE TABLE field_session (mode TEXT, revision TEXT)')
                    db.execute('INSERT INTO field_session VALUES (?,?)', (self.mode, self.revision))
                    db.execute('''CREATE TABLE field_intents (
                        command_id TEXT PRIMARY KEY, waypoint_id TEXT, map_revision TEXT,
                        phase TEXT, receipt TEXT)''')
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        if self._db is not None:
            self._db.close()
        self._db = self._grant = None
        self._file.close()

    def _latest(self):
        row = self._db.execute('SELECT * FROM field_intents ORDER BY rowid DESC LIMIT 1').fetchone()
        if row is None:
            return None, None, None
        return (Proposal(*tuple(row)[:3]), row['phase'],
                json.loads(row['receipt']) if row['receipt'] else None)

    def pending(self):
        with self._lock:
            request, phase, _ = self._latest()
            return request if phase == 'PREPARED' else None

    def grant(self, proposal, local_grant, **plan):
        """Only for the local operator. Supply owner.grant plus the locally verified plan."""
        with self._lock:
            current, phase, _ = self._latest()
            if type(proposal) is not Proposal or current != proposal or phase != 'PREPARED':
                raise ValueError('stale proposal')
            self._grant = None
            local_grant(current.command_id, current.waypoint_id, **plan)
            self._grant = current

    def grant_and_submit(self, proposal, local_grant, **plan):
        """Explicit local final action for short-lived plans. Do not block a ROS executor."""
        loop = self._loop
        if loop is None:
            raise RuntimeError('console not running')
        self.grant(proposal, local_grant, **plan)
        return asyncio.run_coroutine_threadsafe(self._action(proposal.command_id, 'submit'), loop)

    async def _api(self, path, *, post=False, body=None):
        response = await self._client.request('POST' if post else 'GET', path, json=body)
        _require(response.status_code in (200, 409, 422), 503)
        data = response.json()
        _require(isinstance(data, dict), 503)
        return response.status_code, data

    async def _context(self):
        status, ctx = await self._api('context')
        active = ctx.get('active_command_id')
        _require(status == 200 and ctx.keys() == {
                     'mode', 'map_revision', 'active_command_id', 'waypoints', 'blocked_reason',
                     'ready', 'can_cancel', 'current_pose', 'recovery_reason'}
                 and ctx['recovery_reason'] in (
                     None, 'restart', 'review_required', 'readiness_lost', 'result_timeout')
                 and (ctx['recovery_reason'] is None or
                      (ctx.get('ready') is False and ctx.get('blocked_reason') in ('review', 'owner_busy')))
                 and ctx.get('mode') == self.mode
                 and ctx.get('map_revision') == self.revision
                 and type(ctx.get('ready')) is bool and type(ctx.get('can_cancel')) is bool
                 and isinstance(ctx.get('waypoints'), list) and set(ctx['waypoints']) <= _STOPS
                 and (active is None or isinstance(active, str) and re.fullmatch(_ID, active)), 503)
        return ctx

    def _record(self, proposal, receipt):
        with self._lock:
            current, phase, previous = self._latest()
            _require(current == proposal and phase == 'SUBMITTED'
                     and receipt.keys() == {'command_id', 'waypoint_id', 'map_revision',
                                            'revision', 'goal_uuid', 'state'}
                     and all(receipt.get(k) == v for k, v in asdict(current).items())
                     and isinstance(receipt.get('goal_uuid'), str)
                     and re.fullmatch('[0-9a-f]{32}', receipt['goal_uuid'])
                     and type(receipt.get('revision')) is int and receipt['revision'] >= 1
                     and receipt.get('state') in _STATES, 503)
            if previous:
                if receipt == previous:
                    return  # Polling is read-only until A changes the receipt.
                before, after = previous['state'], receipt['state']
                # Polls can skip intermediate states. A higher revision still
                # cannot resurrect a terminal goal or release a review hold.
                _require(receipt['goal_uuid'] == previous['goal_uuid']
                         and receipt['revision'] > previous['revision']
                         and before not in ('ARRIVED', 'FAILED', 'CANCELED', 'CLOSED_UNCONFIRMED')
                         and (before != 'REVIEW' or after == 'CLOSED_UNCONFIRMED')
                         and (before != 'CANCELING' or after not in (
                             'NAVIGATING', 'WAITING_OBSTACLE', 'CANCELING'))
                         and after != 'ACCEPTED', 503)
            with self._db as db:
                db.execute('UPDATE field_intents SET receipt=? WHERE command_id=?',
                           (json.dumps(receipt), current.command_id))

    async def _get(self, proposal):
        code, receipt = await self._api('commands/' + proposal.command_id)
        _require(code == 200, 503)
        self._record(proposal, receipt)
        return receipt

    async def _status(self):
        ctx = await self._context()
        with self._lock:
            current, phase, _ = self._latest()
            granted = self._grant is not None and self._grant == current
        receipt = await self._get(current) if phase == 'SUBMITTED' else None
        active = ctx['active_command_id']
        if active and (not current or active != current.command_id):
            code, other = await self._api('commands/' + active)
            _require(code == 200 and other.get('command_id') == active
                     and other.get('state') in _STATES and other.get('map_revision') == self.revision, 503)
            ctx['other_state'] = other['state']
        # Never send map coordinates, A's URL or its bearer credential to the browser.
        ctx['located'] = ctx.pop('current_pose', None) is not None
        return dict(context=ctx, phase=phase, proposal=asdict(current) if current else None,
                    receipt=receipt, granted=granted and ctx['ready'])

    async def _prepare(self, body):
        _require(isinstance(body, dict) and body.keys() == {'waypoint_id', 'map_revision'}
                 and isinstance(body['waypoint_id'], str), 422)
        ctx = await self._context()
        _require(body['map_revision'] == self.revision and body['waypoint_id'] in ctx['waypoints']
                 and ctx['current_pose'] and ctx['active_command_id'] is None
                 and ctx['blocked_reason'] in (None, 'not_ready'))
        with self._lock:
            current, phase, previous = self._latest()
            if phase == 'PREPARED':
                _require(current.waypoint_id == body['waypoint_id'])
                return asdict(current)
            _require(phase != 'SUBMITTED' or previous and previous['state'] == 'ARRIVED')
            current = Proposal(uuid4().hex, body['waypoint_id'], self.revision)
            with self._db as db:
                db.execute("INSERT INTO field_intents VALUES (?,?,?,'PREPARED',NULL)",
                           (current.command_id, current.waypoint_id, current.map_revision))
            return asdict(current)

    async def _action(self, cid, operation):
        # A may already be driving while the submit reply (or E's refresh)
        # is pending. Serialize cancels with each other, never with that reply.
        queue = self._cancel_serial if operation == 'cancel' else self._serial
        async with queue:
            with self._lock:
                current, phase, _ = self._latest()
                _require(current and current.command_id == cid)
                if operation == 'discard':
                    _require(phase == 'PREPARED')
                    self._grant = None
                    with self._db as db:
                        db.execute("UPDATE field_intents SET phase='DISCARDED' WHERE command_id=?", (cid,))
                    return {'discarded': True}
            if operation == 'cancel':
                _require(phase == 'SUBMITTED')
                ctx = await self._context()
                if ctx['active_command_id'] != cid or not ctx['can_cancel']:
                    receipt = await self._get(current)
                    _require(receipt['state'] not in ('ACCEPTED', 'NAVIGATING', 'WAITING_OBSTACLE'))
                    return receipt
                code, data = await self._api('commands/' + cid + '/cancel', post=True)
                _require(code == 200)
                self._record(current, data)
                return data
            _require(operation == 'submit', 404)
            if phase == 'SUBMITTED':
                return await self._get(current)
            with self._lock:
                _require(phase == 'PREPARED' and self._grant == current)
                self._grant = None
                # Commit the intent before the first send. A lost reply, including
                # a process restart, permits only GET for this ID from here on.
                with self._db as db:
                    db.execute("UPDATE field_intents SET phase='SUBMITTED' WHERE command_id=?", (cid,))
            code, data = await self._api('commands', post=True, body=asdict(current))
            if code != 200:
                if code == 409 and data.get('reason') in ('owner_busy', 'not_ready', 'unknown_stop_or_map'):
                    with self._lock, self._db as db:
                        db.execute("UPDATE field_intents SET phase='REJECTED' WHERE command_id=?", (cid,))
                raise HTTPException(code, 'not_available')
            self._record(current, data)
            return data

    def _app(self, port, secret):
        @asynccontextmanager
        async def lifespan(app):
            async with _link(*self._link) as client:
                self._client, self._serial = client, asyncio.Lock()
                self._cancel_serial = asyncio.Lock()
                self._loop = asyncio.get_running_loop()
                try:
                    yield
                finally:
                    self._loop = self._grant = None

        app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None,
                      redirect_slashes=False)
        host = f'127.0.0.1:{port}'

        @app.middleware('http')
        async def private(request: Request, call_next):
            try:
                headers = request.headers
                _require(headers.getlist('host') == [host] and not request.url.query
                         and b'%' not in request.scope['raw_path']
                         and headers.getlist('origin') in ([], ['http://' + host]), 403)
                if request.method != 'GET' or request.url.path != '/':
                    auth = headers.getlist('authorization')
                    _require(len(auth) == 1 and secrets.compare_digest(
                        auth[0].encode(), b'Bearer ' + secret.encode()), 401)
                if request.method == 'POST':
                    size = headers.getlist('content-length')
                    _require('transfer-encoding' not in headers and 'content-encoding' not in headers
                             and len(size) == 1
                             and size[0].isdecimal() and int(size[0]) <= 1024, 422)
                response = await call_next(request)
            except HTTPException as exc:
                response = JSONResponse({'detail': 'not_available'}, exc.status_code)
            except Exception:
                response = JSONResponse({'detail': 'result_unknown'}, 503)
            response.headers['Cache-Control'] = 'no-store'
            response.headers['Content-Security-Policy'] = (
                "default-src 'none'; connect-src 'self'; style-src 'unsafe-inline'; "
                "script-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
            return response

        @app.get('/')
        async def panel():
            return FileResponse(Path(__file__).with_name('web_control.html'))

        @app.get('/api/field')
        async def status():
            # A slow receipt refresh must not hold the cancellation or grant
            # queue. _record rechecks the ID and revision after each await.
            return await self._status()

        @app.post('/api/field/prepare')
        async def prepare(request: Request):
            _require(request.headers.getlist('content-type') == ['application/json'], 422)
            try:
                data = json.loads((await request.body()).decode(), object_pairs_hook=_unique)
            except (ValueError, RecursionError):
                raise HTTPException(422, 'invalid_request') from None
            async with self._serial:
                return await self._prepare(data)

        @app.post('/api/field/{cid}/{operation}')
        async def action(request: Request, cid: str, operation: str):
            _require(not await request.body(), 422)
            return await self._action(cid, operation)

        return app

    @contextmanager
    def serve(self):
        """Yield the local port and a distinct operator credential, never A's token."""
        if self._db is None or self._loop is not None:
            raise RuntimeError('expected one open field console')
        secret = secrets.token_urlsafe(32)
        with socket.socket() as sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
            config = uvicorn.Config(self._app(port, secret), access_log=False,
                                    log_level='error', proxy_headers=False, ws='none')
            server = uvicorn.Server(config)
            thread = threading.Thread(target=server.run, kwargs={'sockets': [sock]}, daemon=True)
            thread.start()
            try:
                deadline = time.monotonic() + 5
                while not server.started:
                    if not thread.is_alive() or time.monotonic() >= deadline:
                        raise RuntimeError('field console startup failed')
                    time.sleep(.01)
                yield port, secret
            finally:
                server.should_exit = True
                thread.join(timeout=5)
                if thread.is_alive():
                    raise RuntimeError('field console shutdown failed')
