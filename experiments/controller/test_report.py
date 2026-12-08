import gzip
import json
from pathlib import Path

import pytest

from report import load, measure


def test_pilot_is_not_a_success():
    leg = load(Path(__file__).parent / 'results', 'pilot')[0]
    row = measure('pilot', leg)
    assert (row['status'], row['code']) == (6, 105)
    assert row['end_error'] == pytest.approx(.190, abs=.001)
    assert row['near_gap'] == pytest.approx(.559, abs=.001)


def test_run_with_wrong_inputs_is_rejected(tmp_path):
    folder = tmp_path/'RPP1'
    folder.mkdir()
    with gzip.open(folder/'trace.json.gz', 'wt') as f:
        json.dump(dict(profile='DWB'), f)
    with pytest.raises(ValueError, match='input mismatch'):
        load(tmp_path, 'RPP1')


def test_missing_world_data_is_rejected():
    leg = load(Path(__file__).parent / 'results', 'pilot')[0]
    leg['samples'][1][0] = leg['samples'][0][0]
    with pytest.raises(ValueError, match='invalid samples'):
        measure('pilot', leg)


def test_reverse_is_relative_to_heading():
    from metrics import reverse_distance
    import numpy as np
    # Same world direction. Facing west on the first metre, east on the second.
    assert reverse_distance(np.array([[0, 0], [-1, 0], [-2, 0]]),
                            np.array([np.pi, 0, 0])) == pytest.approx(1)


def test_static_archive_checksums_and_counts():
    import csv
    from report import sha
    root = Path(__file__).parent/'results'
    with (root/'manifest.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 16
    assert {r['trial'] for r in rows} == {'pilot'} | {
        f'{p}{i}' for p in ('DWB', 'MPPI', 'RPP') for i in range(1, 6)}
    for row in rows:
        trial = row['trial']
        trace = root/trial/'trace.json.gz'
        assert sha(trace) == row['trace_sha256']
        with gzip.open(trace) as f:
            run = json.load(f)
        assert row['paths_sha256'] == run['paths']
        assert row['profiles_sha256'] == run['config']
        assert row['profile'] == run['profile']
        legs = load(root, trial)
        if trial != 'pilot':
            assert len(legs) == 5
            assert all(l['status'] == 4 and l['code'] == 0 for l in legs)
