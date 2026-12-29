"""Synthetic stop sheets. No ROS, real measurements or approvals."""
import csv
import json
import math
from pathlib import Path
from uuid import UUID

import pytest

from . import arrival_review

TEMPLATE = (Path(__file__).resolve().parents[3] /
            'ros2_ws/src/amr_navigation/config/stop_error_sheet.template.csv')


@pytest.fixture(autouse=True)
def checked_out_loader(monkeypatch):
    monkeypatch.syspath_prepend(str(TEMPLATE.parents[1]))


def entry(n, **changes):
    row = dict(run_id=f'trial-{n}', goal_uuid=UUID(int=n).hex, date='2026-12-29',
               target='HOME', approach='from_east', approach_bearing_deg=0,
               result='SUCCEEDED', tape_forward_m=.08, tape_left_m=0,
               tape_dyaw_deg=math.degrees(.10))
    return dict(row, **changes)


def sheet(tmp_path, *records, extra=()):
    path = tmp_path/'synthetic.csv'
    fields = TEMPLATE.read_text().strip().split(',') + list(extra)
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(records)
    return path


def test_floor_position_or_yaw_count_once_per_arrival(tmp_path):
    rows = [entry(1, tape_forward_m=.06, tape_left_m=-.06),
            entry(2, tape_dyaw_deg=-6), entry(3, amcl_dx_m=5.)]
    out = arrival_review.review(sheet(tmp_path, *rows))
    assert out['decision'] == 'review_aruco' and out['groups'][0]['exceeded'] == 2
    assert out['diagnostic_only'] and not out['motion_authorized']
    assert 'trial-' not in json.dumps(out) and rows[0]['goal_uuid'] not in json.dumps(out)
    rows = [entry(1, tape_forward_m=.081, tape_dyaw_deg=6), entry(2), entry(3)]
    out = arrival_review.review(sheet(tmp_path, *rows))
    assert out['decision'] == 'below_threshold' and out['groups'][0]['exceeded'] == 1


@pytest.mark.parametrize('bad', [
    dict(result='ABORTED'), dict(result='APPROVED'), dict(approach='from_west'),
    dict(target='S1'), dict(tape_dyaw_deg='', amcl_dyaw_rad=1.),
    dict(tape_left_m='', amcl_dy_m=.4), dict(goal_uuid='0'*32),
    dict(goal_uuid=str(UUID(int=1))), dict(run_id='trial-1'), dict(run_id=' trial-1 '),
    dict(date='2026-12-28'), dict(tape_forward_m='nan'), dict(approach_bearing_deg=180),
])
def test_do_not_skip_bad_rows_or_mix_approaches(tmp_path, bad):
    rows = [entry(i, tape_forward_m=.1) for i in range(1, 5)]
    rows[2] = entry(3, **bad)
    result = arrival_review.review(sheet(tmp_path, *rows))
    assert result['decision'] == 'hold' and not result['motion_authorized']


def test_last_three_not_cherry_picked(tmp_path):
    result = arrival_review.review(sheet(tmp_path, entry(1, tape_forward_m=.2),
                                         entry(2, tape_forward_m=.1), entry(3), entry(4)))
    assert result['decision'] == 'below_threshold'


def test_unmeasured_and_injected_authority(tmp_path, capsys):
    for path in (None, TEMPLATE, tmp_path/'missing.csv', sheet(tmp_path, entry(1), entry(2))):
        assert arrival_review.review(path)['decision'] == 'hold'
    rows = [entry(i, motion_authorized=True) for i in range(1, 4)]
    arrival_review.main([str(sheet(tmp_path, *rows, extra=['motion_authorized']))])
    out = json.loads(capsys.readouterr().out)
    assert out['decision'] == 'hold' and not out['motion_authorized']
