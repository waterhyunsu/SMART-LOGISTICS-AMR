"""Run E's existing FastAPI logistics UI against the A-1 loopback fixture only.

Start combined_mock.py first, then run with PYTHONPATH=web_control and
--database pointing to a new file, separate from the A ledger.
"""
import argparse
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory


def pin_mock_navigation(url):
    """Keep E's navigation proxy on the verified logistics owner and its fixture map."""
    os.environ.update(NAV_MODE='AUTO', NAV_A_URL=url)
    for key in ('NAV_MAP_FILE', 'NAV_MAP_REVISION', 'NAV_STOPS_FILE'):
        os.environ.pop(key, None)


def display_files(context, directory, fallback):
    """Render only the bundled SIM geometry after independently checking its revision."""
    if context['map_revision'] == 'classroom-example-01':
        return fallback, ''
    # This file is launched by path with only web_control on PYTHONPATH.
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
    from experiments.classroom_prep.map.check_map import inspect_files
    from experiments.classroom_prep.map.prepare_pair import SIM
    from experiments.classroom_prep.map.reconcile import map_revision
    from experiments.classroom_prep.dispatch.unified_mock import order_points

    meta, waypoints = SIM / 'maps/board_detour.yaml', SIM / 'waypoints.yaml'
    checked, points, *_ = inspect_files(meta, waypoints)
    revision = map_revision(checked['sha256'])
    if revision != context['map_revision']:
        raise ValueError('unexpected unified MOCK map revision')
    stops = directory / 'stops.json'
    stops.write_text(json.dumps({'stops': {k: points[k] for k in context['waypoints']},
                                 'source': 'classroom SIM'}), encoding='utf-8')
    os.environ.update(NAV_MAP_FILE=str(meta), NAV_MAP_REVISION=revision, NAV_STOPS_FILE=str(stops))
    if context['waypoints'] == ['S1', 'HOME']:
        # The legacy order form expects PICKUP_1 and DROP_1.
        waypoints = directory / 'orders.json'
        records = list(order_points(points, context['waypoints']).values())
        waypoints.write_text(json.dumps({'waypoints': records, 'source': 'classroom SIM'}),
                             encoding='utf-8')
    return waypoints, meta


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--database', required=True, type=Path, help='new E test database')
    parser.add_argument('--a-port', type=int, default=18766)
    parser.add_argument('--port', type=int, default=8000)
    args = parser.parse_args()

    # app.main normally instantiates a default app and opens E's regular DB.
    os.environ['WEB_CONTROL_NO_APP'] = '1'
    import httpx
    import uvicorn
    from app.http_mission import HttpMissionClient
    from app.main import BASE_DIR, create_app

    url = f'http://127.0.0.1:{args.a_port}'
    with httpx.Client(base_url=url, trust_env=False, timeout=3) as probe:
        try:
            context = probe.get('/v1/navigation/context').raise_for_status().json()
            mode = context['mode']
            source = probe.get('/v1/state').raise_for_status().json()['source']
        except (httpx.HTTPError, ValueError, KeyError, TypeError):
            parser.error('start the A-1 combined MOCK first')
        if (mode, source) != ('MOCK', 'MOCK'):
            parser.error('both endpoints must be MOCK')
    if args.database.resolve() == (BASE_DIR / 'data/web_control.db').resolve():
        parser.error('use a dedicated test DB outside the default E database')
    try:
        args.database.touch(exist_ok=False, mode=0o600)
    except OSError as error:
        parser.error(f'use a new, separate E database ({error})')

    pin_mock_navigation(url)
    client = HttpMissionClient(url, transport=httpx.AsyncHTTPTransport(trust_env=False))
    with TemporaryDirectory() as folder:
        orders, meta = display_files(context, Path(folder), BASE_DIR / 'config/waypoints.json')
        app = create_app(db_path=args.database, client=client, run_mode='MOCK',
                         waypoints_file=orders, map_file=meta)
        uvicorn.run(app, host='127.0.0.1', port=args.port)


if __name__ == '__main__':
    main()
