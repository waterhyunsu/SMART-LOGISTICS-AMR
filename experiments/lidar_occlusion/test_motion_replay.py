"""Archived PC format, synthetic poses only."""
from math import tau

import pytest

from .motion_replay import replay


def test_alignment_and_motion_replay():
    def frame(stamp):
        return dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/240,
                    range_min=.03, range_max=8., ranges=[None]+[2.]*239)

    data = dict(odometry=[[200000000, 0., 0., 0.], [300000000, .003, 0., 0.]],
                scans=[frame(i*100000000) for i in (1, 2, 3, 4)])
    data['scans'][2]['ranges'][90] = .17
    result = replay(data)
    assert not result['motion_authorized']
    assert result['counts']['no_odom'] == 2
    assert result['counts']['near_frames'] == result['counts']['occupied'] == 1
    data['scans'].reverse()
    with pytest.raises(ValueError):
        replay(data)
