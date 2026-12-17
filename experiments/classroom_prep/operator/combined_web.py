"""Run E's existing FastAPI logistics UI against the A-1 loopback fixture only.

Start combined_mock.py first, then run with PYTHONPATH=web_control and
--database pointing to a new file, separate from the A ledger.
"""
import argparse
import os
from pathlib import Path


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
            mode = probe.get('/v1/navigation/context').raise_for_status().json()['mode']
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

    client = HttpMissionClient(url, transport=httpx.AsyncHTTPTransport(trust_env=False))
    app = create_app(db_path=args.database, client=client, run_mode='MOCK',
                     waypoints_file=BASE_DIR / 'config/waypoints.json', map_file='')
    uvicorn.run(app, host='127.0.0.1', port=args.port)


if __name__ == '__main__':
    main()
