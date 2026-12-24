import json
from http.client import HTTPConnection
from urllib.parse import urlsplit

import pytest

from .circuit import Circuit, ROUTE, boxes
from .session import CircuitSession, Session
from experiments.classroom_prep.map.draft_points import load_draft


def test_raster():
    assert list(boxes([[True, True, False, True], [False]*4], .5, [-1., -1.])) == [
        (-.5, -.25, 1., .5, .6), (.75, -.25, .5, .5, .6)]
    assert CircuitSession.goal_timeout == 75 and Session.goal_timeout == 25


def test_sim_command(tmp_path):
    source = tmp_path/'test.yaml'
    source.write_text("image: test.pgm\nresolution: 0.5\norigin: [0, 0, 0]\nnegate: 0\n"
                      "free_thresh: 0.2\noccupied_thresh: 0.65\n")
    image = tmp_path/'test.pgm'
    image.write_bytes(b"P5\n5 2\n255\n" + bytes([254]*10))
    draft = load_draft(source)['draft']
    draft['candidates'] = {k: dict(x_m=.25+.5*i, y_m=.25, yaw_rad=0.)
                           for i, k in enumerate(ROUTE[:-1])}
    points = tmp_path/'draft.json'
    points.write_text(json.dumps(draft))
    dest = tmp_path/'run'
    obstacle = [1., .75, .25, .25, .5]
    c = Circuit(source, points, dest, obstacle)
    assert not dest.stat().st_mode & 0o077
    assert json.loads(c.config.read_text())['walls'] == [obstacle]
    assert (dest/image.name).read_bytes() == image.read_bytes()
    with pytest.raises(FileExistsError):
        Circuit(source, points, dest, obstacle)
    c.record(1., 0., 0., 0., 0.)
    c.record(2., 3., 4., 0., 0.)
    assert c.state['distance'] == 5.
    server = c.serve()
    try:
        url = (dest/'url').read_text()

        def post(path, origin=url):
            conn = HTTPConnection(urlsplit(url).netloc, timeout=2)
            conn.request('POST', path, headers={'Origin': origin, 'X-Moveit-Sim': '1'})
            code = conn.getresponse().status
            conn.close()
            return code

        assert post('/start') == 409
        c.state['status'] = 'READY'
        assert post('/start', 'https://example.org') == 403
        assert post('/cmd_vel') == 409
        assert not c.start.is_set()
        assert post('/start') == 202 and post('/start') == 409
        assert post('/stop') == 202 and c.stop.is_set()
    finally:
        server.shutdown()
        server.server_close()


def test_sizing_uses_path_not_displacement():
    from .audit_circuit import measure
    rows = [(1, 0., 0., 3.14, 0.), (2, .5, 0., -3.14, 0.), (3, 0., 0., 3.14, 0.)]
    r = measure(rows, [1., 0., .5, .5])
    assert r['total_turn_rad'] < .01 and r['world_m'] == 1.
    assert r['center_to_box_m'] == .25 and r['exceeded'] == ['distance']
    assert r['optimistic_s'] == 33.33
    with pytest.raises(ValueError):
        measure(rows+rows)


def test_audit_requires_complete_goals_and_compares_initial_path():
    from .audit_circuit import audit
    data = dict(state=dict(status='DONE', mode='SIM', index=5, route=ROUTE, obstacle=None),
                legs={n: dict(status=4, end_sample=i+2) for i, n in enumerate(ROUTE[1:])},
                plans=[(i, [(0, 0), (2, 0)], i+1) for i in range(5)],
                track=[(i, 2*i, 0., 0., 0.) for i in range(6)])
    report = audit(data)
    assert report['HOME']['study_distance_margin_m'] == .2
    assert report['S1']['exceeded'] == ['distance']
    data['state']['status'] = 'FAILED'
    with pytest.raises(ValueError):
        audit(data)
