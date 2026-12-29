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
                ranges.append(backdrop(x, y, direction) if callable(backdrop) else backdrop)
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


def _room(x, y, angle):
    # Four fixed walls, independent of the sensor motion.
    u, v = cos(angle), sin(angle)
    return min(((1.5 if u > 0 else -1.8)-x)/u, ((2.4 if v > 0 else -1.2)-y)/v)


@pytest.mark.parametrize('target', [False, True])
@pytest.mark.parametrize('yaw', [0., -15., 15.])
def test_both_static_room_views_and_projected_target_matter(target, yaw):
    pose = (-.25, .05, yaw)
    base, _ = _scene(-56, backdrop=_room)
    other, _ = _scene(-56, pose, target=target, backdrop=_room)
    result = report(base, second=other, relative_pose=pose)
    assert result['second_parallax']['consistent']
    # At +15 degrees a post clips the required angular envelope even in an
    # empty room. Good registration does not compensate for poor visibility.
    assert (-56 in result['forward']['second_unresolved_deg']) == (target or yaw == 15.)
    assert bool(result['forward']['second_return_frames']['-56']) == target
    assert not result['real_evidence'] and not result['motion_authorized']


@pytest.mark.parametrize('fault', ['same', 'yaw_only', 'wrong_sign', 'one_wall'])
def test_unsupported_laser_translation_cannot_reduce_unknown_directions(fault):
    pose = (-.25, .05, 0.)
    measured = dict(same=(0., 0., 0.), yaw_only=(0., 0., 15.),
                    wrong_sign=(.25, -.05, 0.), one_wall=pose)[fault]
    base, _ = _scene(-56, backdrop=_room)
    other, _ = _scene(-56, measured, target=False, backdrop=_room)
    if fault == 'one_wall':
        for row in other['scans']:
            row['ranges'][45:] = [None]*(len(row['ranges'])-45)
    result = report(base, second=other, relative_pose=(*pose[:2], measured[2]))
    assert not result['second_parallax']['consistent']
    for side in ('forward', 'reverse'):
        assert result[side]['second_unresolved_deg'] == result[side]['target_deg']


def test_turn_about_chassis_centre_is_not_independent_translation():
    # A laser 64 mm behind the chassis centre moves on a quarter-circle.
    pivot = (.064, -.064, 90.)
    base, _ = _scene(-56, backdrop=_room)
    other, _ = _scene(-56, pivot, backdrop=_room)
    check = report(base, second=other, relative_pose=pivot)['second_parallax']
    assert not check['consistent']
    assert all(row['best_stationary'] >= row['matches'] for row in check['checks'])


def test_each_reference_must_independently_support_the_second_pose():
    pose = (-.25, .05, 0.)
    base, _ = _scene(-56, backdrop=_room)
    repeat, _ = _scene(-56, pose, backdrop=_room)
    other, _ = _scene(-56, pose, backdrop=_room)
    for row in other['scans']:
        row['stamp_ns'] += 4_000_000_000
    result = report(base, repeat=[repeat], second=other, relative_pose=pose)
    assert [row['consistent'] for row in result['second_parallax']['checks']] == [
        True, True, False, False]
    assert not result['second_parallax']['consistent']
    assert result['forward']['second_unresolved_deg'] == result['forward']['target_deg']


@pytest.mark.parametrize('changed', ['reference', 'second'])
@pytest.mark.parametrize('start, end', [(0, 12), (12, 24), (3, 24)])
def test_transient_minimum_does_not_establish_a_static_background(changed, start, end):
    pose = (-.25, .05, 0.)
    base, _ = _scene(-56, backdrop=_room)
    other, _ = _scene(-56, pose, target=False, backdrop=_room)
    rows = (base if changed == 'reference' else other)['scans']
    # The closest ranges still fit perfectly. The other half of this
    # stationary window sees a completely different set of surfaces.
    for row in rows[start:end]:
        row['ranges'] = [r if r <= .30 else r + .5 for r in row['ranges']]
    result = report(base, second=other, relative_pose=pose)
    assert not result['second_parallax']['consistent']
    assert -56 in result['forward']['second_unresolved_deg']
    for side in ('forward', 'reverse'):
        assert result[side]['second_unresolved_deg'] == result[side]['target_deg']
    assert not result['real_evidence'] and not result['motion_authorized']


def test_local_change_leaves_that_target_unresolved_even_when_room_matches():
    pose = (-.25, .05, 0.)
    base, _ = _scene(-56, backdrop=_room)
    other, _ = _scene(-56, pose, target=False, backdrop=_room)
    for row in other['scans'][12:]:
        for i, depth in enumerate(row['ranges']):
            a = degrees(row['angle_min'] + i*row['angle_increment'])
            if 325 < a < 335 and depth > .30:
                row['ranges'][i] = depth + .5
    result = report(base, second=other, relative_pose=pose)
    assert result['second_parallax']['consistent']
    side = result['forward']
    assert -56 not in side['second_unsupported_deg']
    assert -56 in side['second_unresolved_deg']
    assert -56 in side['second_unstable_deg']
    assert 57 not in side['second_unstable_deg']
    assert not result['motion_authorized']

@pytest.mark.parametrize('depth,frames', [(None, 0), (.01, 0), (.52, 1)])
def test_second_origin_error_keeps_blind_edge_unresolved(depth, frames):
    """The transform has 2 cm of uncertainty in addition to the original sweep."""
    pose = (-.25, .05, 0.)
    base, _ = _scene(-56, backdrop=_room)
    other, _ = _scene(-56, pose, target=False, backdrop=_room)
    # The -40 degree bin overlaps the transformed -56 degree sector only
    # after including the relative origin error. Remove the whole bin or
    # inject one near echo or a direct endpoint in the uncertainty envelope.
    for row in other['scans'] if depth is None else other['scans'][:1]:
        for i in range(len(row['ranges'])):
            angle = degrees(row['angle_min'] + i*row['angle_increment'])
            if round(wrap(angle)) == -40:
                row['ranges'][i] = depth
    result = report(base, second=other, relative_pose=pose)
    assert result['second_parallax']['consistent']
    side = result['forward']
    assert -56 in side['second_unsupported_deg']
    assert -56 in side['second_unresolved_deg']
    assert side['second_return_frames']['-56'] == frames
    assert not result['motion_authorized'] and result['clearance'] == 'unknown'
