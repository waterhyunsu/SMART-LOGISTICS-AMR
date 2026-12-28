"""Optional E + A loopback checks. Requires web_control/requirements.txt and aiohttp."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import os
from pathlib import Path
import socket
import subprocess
import sys
from threading import Barrier
import time


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


@contextmanager
def _server(script, path, probe, *args):
    import pytest
    httpx = pytest.importorskip('httpx')
    for package in ('uvicorn', 'fastapi', 'aiohttp'):
        pytest.importorskip(package)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    cmd = [sys.executable, str(HERE / script), '--database', str(path), '--port', str(port), *args]
    env = dict(os.environ, DB_PATH=str(path.parent / 'wrong.sqlite'), NO_PROXY='127.0.0.1',
               PYTHONPATH=os.pathsep.join(str(ROOT / p) for p in
                                          ('ros2_ws/src/mission_manager', 'web_control')))
    proc = subprocess.Popen(cmd, env=env)
    try:
        with httpx.Client(base_url=f'http://127.0.0.1:{port}', trust_env=False) as client:
            deadline = time.monotonic() + 10
            while True:
                assert proc.poll() is None, f'{script} exited before serving'
                try:
                    client.get(probe).raise_for_status()
                    break
                except httpx.ConnectError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.05)
            yield client
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def test_web_and_navigation_cannot_both_start(tmp_path):
    for first in ('navigation', 'logistics', 'race'):
        folder = tmp_path / first
        folder.mkdir()
        with _server('combined_mock.py', folder / 'a.sqlite', '/v1/state', '--scenario', 'hold') as a:
            with _server('combined_web.py', folder / 'e.sqlite', '/api/config',
                         '--a-port', str(a.base_url.port)) as e:
                assert e.get('/api/config').json()['run_mode'] == 'MOCK'
                job = e.post('/api/job-requests', json={'pickup': 'PICKUP_1', 'dropoff': 'DROP_1'})
                assert job.status_code == 201 and job.json()['status'] == 'ACCEPTED'
                mission = {'mission_id': job.json()['mission_id']}
                context = a.get('/v1/navigation/context').json()
                assert context['mode'] == 'MOCK' and context['ready']
                command = dict(command_id='A1', waypoint_id='S1', map_revision=context['map_revision'])
                if first == 'navigation':
                    assert a.post('/v1/navigation/commands', json=command).json()['state'] == 'ACCEPTED'
                    run = e.post('/api/mission/run', json=mission)
                    assert run.status_code == 200
                    assert run.json() == dict(mission, outcome='rejected', reason='owner_busy')
                    assert not e.get('/api/state').json()['a_state']['run_authorized']
                elif first == 'logistics':
                    assert e.post('/api/mission/run', json=mission).json()['outcome'] == 'accepted'
                    move = a.post('/v1/navigation/commands', json=command)
                    assert move.status_code == 409 and move.json()['reason'] == 'owner_busy'
                    assert a.get('/v1/navigation/context').json()['active_command_id'] is None
                else:
                    start = Barrier(2)

                    def request_run():
                        start.wait(timeout=5)
                        return e.post('/api/mission/run', json=mission)

                    with ThreadPoolExecutor(max_workers=1) as pool:
                        run = pool.submit(request_run)
                        start.wait(timeout=5)
                        move = a.post('/v1/navigation/commands', json=command)
                        response = run.result()
                    assert response.status_code == 200
                    active = a.get('/v1/navigation/context').json()['active_command_id']
                    authorized = e.get('/api/state').json()['a_state']['run_authorized']
                    if move.status_code == 200:
                        assert move.json()['state'] == 'ACCEPTED' and active == 'A1'
                        assert response.json() == dict(mission, outcome='rejected', reason='owner_busy')
                        assert not authorized
                    else:
                        assert move.status_code == 409 and move.json()['reason'] == 'owner_busy'
                        assert response.json()['outcome'] == 'accepted' and authorized
                        assert active is None
        assert not (folder / 'wrong.sqlite').exists()


def test_web_shows_recovery_after_interrupted_logistics(tmp_path):
    ledger = tmp_path / 'a.sqlite'
    with _server('combined_mock.py', ledger, '/v1/state') as a:
        mission = dict(mission_id=a.get('/v1/state').json()['mission_id'])
        job = dict(mission, job_id='bag', pickup='PICKUP_1', dropoff='DROP_1')
        assert a.post('/v1/jobs', json=job).json()['outcome'] == 'accepted'
        assert a.post('/v1/run', json=mission).json()['outcome'] == 'accepted'

    with _server('combined_mock.py', ledger, '/v1/state') as a:
        with _server('combined_web.py', tmp_path / 'e.sqlite', '/api/config',
                     '--a-port', str(a.base_url.port)) as e:
            snapshot = e.get('/api/state').json()
            assert snapshot['a_connected']
            state = snapshot['a_state']
            assert state['mission_status'] == 'recovery_required' and state['recovery_required']
            assert not state['ready'] and not state['run_authorized']
            assert not state.get('robot')
            assert a.get('/v1/navigation/context').json()['blocked_reason'] == 'owner_busy'


def test_combined_web_cannot_inherit_another_navigation_owner(monkeypatch, tmp_path):
    from experiments.classroom_prep.operator.combined_web import pin_mock_navigation

    monkeypatch.setenv('NAV_MODE', 'MOCK')
    monkeypatch.setenv('NAV_A_URL', 'http://127.0.0.1:1')
    for key in ('NAV_MAP_FILE', 'NAV_MAP_REVISION', 'NAV_STOPS_FILE'):
        monkeypatch.setenv(key, 'unrelated')
    pin_mock_navigation('http://127.0.0.1:18766')
    assert os.environ['NAV_MODE'] == 'AUTO'
    assert os.environ['NAV_A_URL'] == 'http://127.0.0.1:18766'
    assert not any(key in os.environ for key in ('NAV_MAP_FILE', 'NAV_MAP_REVISION', 'NAV_STOPS_FILE'))

    # This launcher also supports older E versions without the navigation routes.
    if not (ROOT / 'web_control/app/navigation.py').is_file():
        return
    monkeypatch.setenv('NAV_MODE', 'MOCK')
    monkeypatch.setenv('NAV_A_URL', 'http://127.0.0.1:1')
    with _server('combined_mock.py', tmp_path / 'a.sqlite', '/v1/state', '--scenario', 'hold') as a:
        with _server('combined_web.py', tmp_path / 'e.sqlite', '/api/config',
                     '--a-port', str(a.base_url.port)) as e:
            nav = e.get('/api/nav/config').json()
            assert nav['backend'] == 'a_http'
            assert nav['a_url'] == str(a.base_url).rstrip('/')
            ctx = e.get('/api/nav/context').json()
            cmd = dict(command_id='same_owner', waypoint_id='S1', map_revision=ctx['map_revision'])
            assert e.post('/api/nav/commands', json=cmd).json()['state'] == 'ACCEPTED'
            assert a.get('/v1/navigation/context').json()['active_command_id'] == cmd['command_id']
