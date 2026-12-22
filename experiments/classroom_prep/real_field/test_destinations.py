"""Private handoff contract. All points and files here are synthetic."""
import json

import pytest
import yaml

from experiments.classroom_prep.map import check_map, prepare_pair, reconcile
from .destinations import FieldFiles
from .navigation import FieldNavigation
from .test_navigation import FakeDriver, Transport, TARGETS


def packet(folder, yaw=0.25, extra=None):
    folder.mkdir()
    mapping = folder / 'map.yaml'
    (folder / 'map.pgm').write_bytes(b'P5\n24 22\n255\n' + b'\xff' * (24 * 22))
    mapping.write_text('image: map.pgm\nresolution: 0.05\norigin: [-0.1, -0.1, 0]\n'
                       'negate: 0\nfree_thresh: 0.2\noccupied_thresh: 0.65\n')
    stops = folder / 'waypoints.yaml'
    positions = {'HOME': dict(x=0., y=0., yaw=0.), 'S1': dict(x=.85, y=0., yaw=yaw)}
    positions.update(extra or {})
    stops.write_text(yaml.safe_dump({'frame_id': 'map', 'waypoints': positions}))
    report = check_map.check(mapping, stops)
    evidence = folder / 'd.json'
    evidence.write_text(json.dumps(report))
    pair = folder / 'pair'
    prepare_pair.prepare(mapping, stops, pair, sim_example=False)
    return FieldFiles(mapping, stops, pair, evidence), reconcile.map_revision(report['sha256'])


def test_field_loads_only_reconciled_targets(tmp_path):
    files, revision = packet(tmp_path/'data', extra={'G1': dict(x=.3, y=.4, yaw=-1.)})
    assert files.load(revision) == {'HOME': (0., 0., 0.), 'S1': (.85, 0., .25)}
    nav = FieldNavigation(tmp_path/'field.db', revision, files, Transport(), FakeDriver())
    try:
        assert nav.mode == 'REAL'
        assert not nav.context()['ready']
    finally:
        nav.close()


def test_no_real_from_temporary_dictionary(tmp_path):
    with pytest.raises(ValueError):
        FieldNavigation(tmp_path/'field.db', 'preview', TARGETS, Transport(), FakeDriver())
    assert not (tmp_path/'field.db').exists()


@pytest.mark.parametrize('bad', ['revision', 'waypoint', 'image', 'd', 'b', 'unmeasured'])
def test_handoff_changes_do_not_send_or_create_db(tmp_path, bad):
    files, revision = packet(tmp_path/'data')
    if bad == 'revision':
        revision = '0' * 64
    else:
        path = {'waypoint': files.waypoints, 'image': files.map_yaml.with_suffix('.pgm'),
                'd': files.d_report, 'b': files.pair / 'scenario.yaml',
                'unmeasured': files.waypoints}[bad]
        if bad == 'image':
            path.write_bytes(path.read_bytes()[:-1] + b'\x00')
        else:
            path.write_text({'unmeasured': 'frame_id: map\nwaypoints: {HOME: null, S1: null}',
                             'd': '{}', 'b': 'wrong'}.get(bad, path.read_text() + '\n'))
    t = Transport()
    with pytest.raises(ValueError):
        FieldNavigation(tmp_path/'field.db', revision, files, t, FakeDriver())
    assert not t.sent and not (tmp_path/'field.db').exists()


def test_invalid_heading_even_if_reports_agree(tmp_path):
    files, revision = packet(tmp_path/'data', yaw=90)
    with pytest.raises(ValueError):
        files.load(revision)


def test_bench_ledger_cannot_become_field_or_other_revision(tmp_path):
    files, revision = packet(tmp_path/'files')
    path = tmp_path/'scoped.db'
    FieldNavigation(path, revision, TARGETS, Transport(), FakeDriver(), bench=True).close()
    with pytest.raises(ValueError, match='ledger identity'):
        FieldNavigation(path, revision, files, Transport(), FakeDriver())
    with pytest.raises(ValueError, match='ledger identity'):
        FieldNavigation(path, 'new', TARGETS, Transport(), FakeDriver(), bench=True)
