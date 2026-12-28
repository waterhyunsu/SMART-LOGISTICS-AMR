import math

import pytest

from .relative_preview import preview_75

geometry = pytest.importorskip('geometry_msgs.msg')
GID = b'g'*16


def pose(yaw=0.):
    msg = geometry.PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = 10
    msg.pose.position.x = 1.
    msg.pose.position.y = -2.
    msg.pose.orientation.z = math.sin(yaw/2)
    msg.pose.orientation.w = math.cos(yaw/2)
    return msg


@pytest.mark.parametrize('angle, xy', [(0., (1.75, -2.)), (math.pi/2, (1., -1.25)),
                                        (-math.pi/2, (1., -2.75)), (math.pi, (.25, -2.))])
def test_freezes_home(angle, xy):
    msg = pose(angle)
    preview = preview_75(msg, GID, GID, 10_010_000_000, 9_000_000_000)
    msg.pose.position.x += .5
    assert preview.observed_ns == 8_990_000_000
    assert preview.home == pytest.approx((1., -2., angle))
    assert preview.forward == pytest.approx((*xy, angle))


@pytest.mark.parametrize('issue', ['frame', 'stale', 'future', 'gid', 'quaternion', 'large'])
def test_refuse_unknown_pose(issue):
    msg = pose()
    if issue == 'frame':
        msg.header.frame_id = 'odom'
    if issue == 'quaternion':
        msg.pose.orientation.w = 0.
    if issue == 'large':
        msg.pose.position.x = 1e100
    age = {'stale': 180_000_000, 'future': -1}.get(issue, 0)
    with pytest.raises(ValueError):
        preview_75(msg, GID if issue != 'gid' else b'x'*16, GID, 10_000_000_000+age, 9_000_000_000)
