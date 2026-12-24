"""Private handoff contract. All points and files here are synthetic."""
import json

import pytest
import yaml

from experiments.classroom_prep.map import check_map, prepare_pair, reconcile
from .destinations import FieldFiles
from .navigation import FieldNavigation
from .test_navigation import FakeDriver, Transport, TARGETS


EXTRA = {
    'S2': dict(x=.05, y=.65, yaw=-.75),
    'G1': dict(x=.3, y=.4, yaw=-1.),
    'G2': dict(x=.6, y=.5, yaw=2.),
}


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
    files, revision = packet(tmp_path/'data')
    assert files.load(revision) == {'HOME': (0., 0., 0.), 'S1': (.85, 0., .25)}
    nav = FieldNavigation(tmp_path/'field.db', revision, files, Transport(), FakeDriver())
    try:
        assert nav.mode == 'REAL'
        assert not nav.context()['ready']
    finally:
        nav.close()


def test_five_positions_bound_to_one_report_and_revision(tmp_path):
    files, revision = packet(tmp_path/'data', extra=EXTRA)
    loaded = files.load(revision)
    assert tuple(loaded) == ('HOME', 'S1', 'S2', 'G1', 'G2')
    assert loaded == {'HOME': (0., 0., 0.), 'S1': (.85, 0., .25), 'S2': (.05, .65, -.75),
                      'G1': (.3, .4, -1.), 'G2': (.6, .5, 2.)}
    scenario = yaml.safe_load((files.pair / 'scenario.yaml').read_text())
    assert set(scenario['points']) == {'HOME', 'S1'}
    changed, new_revision = packet(tmp_path/'changed', extra={
        **EXTRA, 'G2': dict(EXTRA['G2'], yaw=1.)})
    assert new_revision != revision
    with pytest.raises(ValueError):
        changed.load(revision)
    changed.d_report.write_bytes(files.d_report.read_bytes())
    with pytest.raises(ValueError):
        changed.load(new_revision)


@pytest.mark.parametrize('extra', [
    {'G1': EXTRA['G1']},
    {**EXTRA, 'X': dict(x=.7, y=.2, yaw=.5)},
    {**EXTRA, 'G2': dict(EXTRA['G2'], yaw=4.)},
])
def test_invalid_catalog_even_if_reports_match(tmp_path, extra):
    files, revision = packet(tmp_path/'data', extra=extra)
    with pytest.raises(ValueError):
        files.load(revision)


def test_duplicate_keys_and_missing_cell_evidence(tmp_path):
    files, revision = packet(tmp_path/'data', extra=EXTRA)
    report = files.d_report.read_text()
    data = json.loads(report)
    del data['pixel_from_top_left']['G2']
    files.d_report.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        files.load(revision)
    files.d_report.write_text(report.replace('"G2":', '"G2": [], "G2":'))
    with pytest.raises(ValueError, match='중복'):
        files.load(revision)
    files.d_report.write_text(report)
    files.waypoints.write_text(files.waypoints.read_text() + '  G2: {x: 0.6, y: 0.5, yaw: 2.0}\n')
    with pytest.raises(ValueError, match='중복'):
        files.load(revision)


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
