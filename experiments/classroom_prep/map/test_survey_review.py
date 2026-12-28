import math

import pytest

from .survey_review import FIELDS, IDS, review, summarize


def samples(names=IDS[:2]):
    return [[name, 'map', str(1000000000 + i*10 + k), str(i+.5), '.5',
             str(math.pi-.01 if k%2 else .01-math.pi), '.0025', '.001']
            for i, name in enumerate(names) for k in range(5)]


@pytest.mark.parametrize('names', [IDS[:2], IDS])
def test_private_review_preserves_wrapped_heading_and_checks_map(tmp_path, names):
    source = tmp_path/'map.yaml'
    source.write_text('image: map.pgm\nresolution: 1\norigin: [0,0,0]\nnegate: 0\n'
                      'free_thresh: 0.2\noccupied_thresh: 0.65\n')
    pgm = tmp_path/'map.pgm'
    pgm.write_bytes(b'P5\n5 1\n255\n' + bytes([254]*5))
    path = tmp_path/'data.csv'
    path.write_text('\n'.join(map(','.join, [FIELDS, *samples(names)])), encoding='utf-8-sig')
    report = review(source, path)
    assert report['motion_authorized'] is False and 'waypoints' not in report
    assert tuple(report['sample_means']) == names
    assert abs(report['sample_means']['HOME']['yaw']) > 3.13
    pgm.write_bytes(pgm.read_bytes()[:-5] + bytes([190]+[254]*4))
    with pytest.raises(ValueError):
        review(source, path)


@pytest.mark.parametrize('column,value', [
    (0, 'G1'), (0, 'S9'), (1, 'odom'), (2, '1000000000'), (2, '0'), (2, '1e9'),
    (3, 'nan'), (4, '.521'), (5, '0'), (6, '.00251'), (7, '-.001'), (7, 'inf')])
def test_invalid_sample(column, value):
    rows = samples()
    rows[1][column] = value
    with pytest.raises(ValueError):
        summarize(rows)


def test_partial_recording():
    with pytest.raises(ValueError):
        summarize(samples()[:-1])
