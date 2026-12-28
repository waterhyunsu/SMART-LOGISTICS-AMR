import math

import pytest

from amr_navigation.stop_error import load, summarize

HEADER = open(__file__.replace('test/test_stop_error.py', 'config/stop_error_sheet.template.csv')).read()


def write(tmp_path, lines):
    p = tmp_path / 's.csv'
    p.write_text(HEADER + '\n'.join(lines) + '\n')
    return p


def test_summary_by_target_and_approach(tmp_path):
    rows = load(write(tmp_path, [
        'r1,2026-12-29,HOME,from_east,0,near315,aa,SUCCEEDED,0.01,0.02,0.03,0.03,-0.04,2,1.5,0,',
        'r2,2026-12-29,HOME,from_east,0,near315,bb,SUCCEEDED,,,,0.06,0.08,-1,2.0,1,',
        'r3,2026-12-29,S1,from_south,-90,home,cc,ABORTED,,,,,,,,,',
        'r4,2026-12-29,S1,from_south,-90,home,dd,SUCCEEDED,0.0,0.0,0.0,,,,,,tape later',
    ]))
    s = summarize(rows)
    home, s1 = s['groups']
    assert home['target'] == 'HOME' and home['runs'] == 2 and home['succeeded'] == 2
    assert home['tape_pos_m'] == dict(n=2, mean=0.075, max=0.1)
    assert home['amcl_pos_m']['n'] == 1 and home['tape_vs_amcl_pos_gap_m']['n'] == 1
    assert home['outside_or_unmeasured'] == ['r2: 0.100 m / 0.017 rad']
    assert s1['tape_pos_m'] is None
    assert s1['outside_or_unmeasured'] == ['r3: ABORTED', 'r4: tape 미측정']


@pytest.mark.parametrize('line', [
    'r1,2026-12-29,X1,a,0,s,aa,SUCCEEDED,,,,,,,,,',
    ',2026-12-29,HOME,a,0,s,aa,SUCCEEDED,,,,,,,,,',
    'r1,2026-12-29,HOME,a,0,s,aa,SUCCEEDED,nan,,,,,,,,',
])
def test_bad_rows_refused(tmp_path, line):
    with pytest.raises(ValueError):
        load(write(tmp_path, [line]))


def test_duplicate_run_refused(tmp_path):
    with pytest.raises(ValueError):
        load(write(tmp_path, ['r1,d,HOME,a,0,s,aa,SUCCEEDED,,,,,,,,,'] * 2))


def test_template_has_no_coordinates():
    cols = HEADER.strip().split(',')
    assert HEADER.count('\n') == 1 and not {'x_m', 'y_m', 'yaw_rad', 'x', 'y'} & set(cols)
