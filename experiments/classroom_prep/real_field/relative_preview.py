"""One ephemeral map-frame HOME and forward target for a direct Nav2 preview.

No waypoint changes, action dispatch, clearance inference or execution approval.
The owner must check localization, stillness and map identity independently.
"""
from dataclasses import dataclass
import math

from .field_inputs import _source, _stamp, _xy


@dataclass(frozen=True)
class RelativePreview:
    home: tuple
    forward: tuple
    observed_ns: int


def preview_75(msg, publisher_gid, expected_gid, wall_ns, steady_ns):
    """Freeze the original heading too. Do not project HOME from the far end."""
    from geometry_msgs.msg import PoseStamped

    _source(msg, PoseStamped, publisher_gid, expected_gid, wall_ns, steady_ns)
    observed = _stamp(msg.header, wall_ns, steady_ns)
    x, y = _xy(msg.pose)
    q = msg.pose.orientation
    yaw = math.remainder(2 * math.atan2(q.z, q.w), math.tau)
    end = (x + .75 * math.cos(yaw), y + .75 * math.sin(yaw), yaw)
    if not math.isclose(math.dist((x, y), end[:2]), .75, abs_tol=1e-9):
        raise ValueError('invalid relative displacement')
    return RelativePreview((x, y, yaw), end, observed)
