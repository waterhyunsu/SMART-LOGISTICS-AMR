"""Synthetic range intersections. No second field recording, drive or DDS."""
from math import cos, degrees, radians, sin, sqrt

import pytest

from .occlusion import wrap
from .recurring import _POST_BANDS_1228
from .translated_view import report


def _scene(angle, pose=None, *, target=True, backdrop=2.):
    # A 10 mm cylinder at a fixed world point behind a post. Its projection
    # must change independently of the chassis-fixed posts at the new pose.
    distance = .26 if abs(angle) < 90 else .23
    x, y, yaw = pose or (0., 0., 0.)
    dx, dy = distance*cos(radians(angle))-x, distance*sin(radians(angle))-y
    rows, seen = [], 0
    for i in range(24):
        start = radians(.125 + .5*(i % 3))
        step = radians(1.5)
        ranges, hit = [], False
        for j in range(240):
            ray = start + j*step
            a = round(wrap(degrees(ray)))
            post = next((lo*.001 for _, first, last, lo, _ in _POST_BANDS_1228
                         if first <= a <= last), None)
            if post:
                ranges.append(post)
                continue
            direction = ray + radians(yaw)
            along = dx*cos(direction) + dy*sin(direction)
            lateral = dx*sin(direction) - dy*cos(direction)
            if target and along > 0 and abs(lateral) <= .005:
                ranges.append(along - sqrt(.005**2-lateral**2))
                hit = True
            else:
                ranges.append(backdrop)
        rows.append(dict(stamp_ns=(i+(40 if pose else 1))*100_000_000,
                         angle_min=start, angle_increment=step, range_min=.16,
                         range_max=8., ranges=ranges))
        seen += hit
    timing = {k: dict(time_ready=True) for k in ('/scan', '/odom')}
    return dict(scans=rows, timing=timing, source='SYNTHETIC_POST_FIXTURE'), seen


@pytest.mark.parametrize('angle,side', [(-56, 'forward'), (57, 'forward'), (123, 'reverse')])
def test_hidden_cylinder_translation_or_persistent_shadow(angle, side):
    base, initial = _scene(angle)
    assert initial == 0
    plan = report(base)[side]
    assert plan['second_return_frames'] is None
    changed = (*plan['hypothetical']['laser_xy_m'], 0.)
    # Translation along the very same line preserves the occlusion.
    same = (-.2*cos(radians(angle)), -.2*sin(radians(angle)), 0.)
    for pose, target, blocked in [(changed, False, False), (changed, True, True),
                                  (same, True, True)]:
        second, seen = _scene(angle, pose, target=target)
        result = report(base, second=second, relative_pose=pose)
        diagnostics = result[side]
        assert (angle in diagnostics['second_unsupported_deg']) == blocked
        assert diagnostics['second_return_frames'][str(angle)] == seen
        assert bool(seen) == (target and pose == changed)
        assert result['clearance'] == result['behind'] == 'unknown'
        assert not result['motion_authorized'] and not result['real_evidence']


def test_foreground_blocks_but_has_no_endpoint_at_original_target():
    base, _ = _scene(-56)
    pose = (-.25, 0., 20.)
    second, _ = _scene(-56, pose, target=False, backdrop=.32)
    side = report(base, second=second, relative_pose=pose)['forward']
    assert -56 in side['second_unsupported_deg']
    assert side['second_return_frames']['-56'] == 0


def test_target_at_a_rotated_second_view_counts_frames_not_beams():
    base, _ = _scene(-56)
    pose = (-.25, .05, 15.)
    second, seen = _scene(-56, pose)
    side = report(base, second=second, relative_pose=pose)['forward']
    assert seen > 0 and side['second_return_frames']['-56'] == seen
