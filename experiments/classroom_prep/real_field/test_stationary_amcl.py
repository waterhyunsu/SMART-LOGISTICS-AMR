"""Synthetic localization checks; no DDS graph, wheel commands or field coordinates."""
import json
import math
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from . import peer_nav as peer
from . import stationary_amcl as loc


def test_private_recording_no_output_in_checkout(tmp_path):
    with pytest.raises(ValueError):
        loc.Capture(loc.Path(__file__).parent/'local_record')
    with pytest.raises(FileExistsError):
        loc.Capture(tmp_path)
    dest = tmp_path/'run'
    c = loc.Capture(dest)
    msg = NS(header=NS(frame_id='base_scan'), angle_min=0., angle_increment=.01,
             angle_max=.035, scan_time=.1, time_increment=.00044,
             range_min=.1, range_max=7., ranges=[.17, float('inf'), float('nan'), 5.])
    c.scan(msg, 1)
    msg.header.frame_id = 'map'
    with pytest.raises(ValueError):
        c.scan(msg, 2)
    c.finish([], {})
    doc = json.loads((dest/'capture.json').read_text())
    assert doc['scans'][0]['ranges'] == [.17, None, None, 5.]
    scan = doc['scans'][0]
    assert scan['frame_id'] == 'base_scan'
    assert (scan['angle_max'], scan['scan_time'], scan['time_increment']) == (.035, .1, .00044)
    assert doc['motion_authorized'] is False
    assert dest.stat().st_mode & 0o077 == 0


def test_diagnostics_do_not_treat_a_heading_wrap_as_motion():
    rows = [(i, 0., 0., y) for i, y in enumerate((0., math.pi-.001, -math.pi+.001))]
    poses = [dict(stamp_ns=i, pose=row[1:]) for i, row in enumerate(rows) if i]
    timing = peer.Timing()
    timing.add(1, 1)
    timing.add(2, 1)
    result = loc.diagnostics(rows, poses, dict(inlier_fraction=.9), rows[1][1:],
                             {'/scan': timing, '/odom': timing})
    assert result['odom_span_deg'] == pytest.approx(math.degrees(.002))
    assert result['tf_angle_deg'] == pytest.approx(math.degrees(.002))
    assert not result['time_ready'] and not result['motion_authorized']
    assert not loc.diagnostics(rows, poses, dict(inlier_fraction=.9), rows[1][1:], {})['time_ready']


def test_raster_rows_and_geometry(tmp_path):
    path = tmp_path/'map.yaml'
    path.write_text('image: m.pgm\nresolution: 0.05\norigin: [-1., -2., 0]\n'
                    'negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n')
    (tmp_path/'m.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([0, 205, 254, 0]))
    hashes, dims, cells = loc.raster(path)
    assert cells == [0, 100, 100, -1] and len(hashes) == 2
    origin = NS(position=NS(x=-1., y=-2., z=0.), orientation=NS(x=0., y=0., z=0., w=1.))
    grid = NS(header=NS(frame_id='map'), data=cells[:],
              info=NS(width=2, height=2, resolution=dims[-1], origin=origin))
    loc.check_grid(grid, dims, cells)
    grid.data[1] = -1
    with pytest.raises(ValueError):
        loc.check_grid(grid, dims, cells)
    grid.data = cells
    origin.position.x = 1.
    with pytest.raises(ValueError):
        loc.check_grid(grid, dims, cells)


@pytest.mark.parametrize('failure', ['overlap','symmetric','sparse','shift','yaw','held_out','no_fit','ok'])
def test_seed_windows(monkeypatch, failure):
    from . import scan_seed
    scans = [{'stamp_ns': i+1} for i in range(80)]
    if failure == 'overlap':
        scans[1]['stamp_ns'] = 1
    def fake(path, data):
        last = data[0]['stamp_ns'] > 1
        a = dict(x=1., y=1., yaw=math.pi, rays=20 if failure == 'sparse' else 160,
                 score=.85, inlier_fraction=.8)
        if last:
            a['yaw'] = 0. if failure == 'yaw' else -math.pi
            a['y'] += .5 if failure == 'shift' else .01
        return [] if failure == 'no_fit' else [a, {'score': .8 if failure == 'symmetric' else .3}]
    monkeypatch.setattr(scan_seed, 'candidates', fake)
    monkeypatch.setattr(scan_seed, 'evaluate', lambda *a: {
        'inlier_fraction': .1 if failure == 'held_out' else .85})
    if failure == 'ok':
        assert loc.seed_from(None, scans)[0] == (1., 1., math.pi)
    else:
        with pytest.raises(ValueError):
            loc.seed_from(None, scans)


@pytest.mark.parametrize('name', ['amcl', 'map_server', 'controller_server', 'bt_navigator',
                                  'collision_monitor', 'docking_server'])
def test_localization_activation_is_bounded(monkeypatch, name):
    rclpy = pytest.importorskip('rclpy')
    from lifecycle_msgs.msg import State, Transition
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', Mock())
    node = Mock()
    node.get_node_names_and_namespaces.return_value = [(name, '/')]
    client = node.create_client.return_value
    client.call_async.return_value.result.return_value = NS(
        success=True, current_state=NS(id=State.PRIMARY_STATE_ACTIVE))
    if name in ('amcl', 'map_server'):
        peer.lifecycle(node, name, True, localization=True)
        reqs = [args[0][0] for args in client.call_async.call_args_list]
        assert [r.transition.id for r in reqs if hasattr(r, 'transition')] == [
            Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]
    else:
        with pytest.raises(ValueError):
            peer.lifecycle(node, name, True, localization=True)
        node.create_client.assert_not_called()


@pytest.mark.parametrize('case', ['full', 'partial_start', 'sparse', 'duplicate', 'malformed'])
def test_capture_visibility_is_optional_and_preserves_all_readings(tmp_path, case):
    recording = loc.Capture(tmp_path/'audited')
    msg = NS(header=NS(frame_id='base_scan'), angle_min=0., angle_increment=math.tau/360,
             range_min=.16, range_max=7., ranges=[])
    for i in range(12):
        partial = (case == 'partial_start' and i == 0) or (case == 'sparse' and i < 2)
        msg.ranges = [2.] * (200 if partial else 360)
        msg.ranges[57] = .163 if i == 0 else math.inf
        if case == 'malformed' and i == 1:
            msg.angle_increment = 0.
        recording.scan(msg, 1 if i == 1 and case == 'duplicate' else i+1)
        msg.angle_increment = math.tau/360
    recording.finish([], {})
    doc = json.loads((recording.directory/'capture.json').read_text())
    assert doc['scans'] == list(recording.scans)
    assert doc['motion_authorized'] is False
    if case in ('full', 'partial_start'):
        visibility = doc['visibility']
        assert visibility['partial'] == int(case == 'partial_start')
        assert visibility['raw_near'] == 1
        assert visibility['regions']['front_left']['no_direct_deg'] == [57]
        assert visibility['motion_authorized'] is False
    else:
        assert 'visibility' not in doc


def test_post_filter_changes_only_localization_copy():
    raw = NS(header=NS(frame_id='base_scan', stamp=42), angle_min=math.radians(-58),
             angle_increment=math.radians(1),
             ranges=[.155, .154, .159, .149, .160, .155, .158, .156])
    filtered = loc.amcl_scan(raw)
    assert raw.ranges == [.155, .154, .159, .149, .160, .155, .158, .156]
    assert filtered.header == raw.header
    assert [i for i, r in enumerate(filtered.ranges) if math.isnan(r)] == [1, 2, 5, 6]
    assert [filtered.ranges[i] for i in (0, 3, 4, 7)] == [.155, .149, .160, .156]
