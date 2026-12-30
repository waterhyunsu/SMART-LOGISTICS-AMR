"""One temporary HOME/F75 pair. No saved goals, web routes or velocity publisher."""
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
import struct
from uuid import uuid4

from experiments.classroom_prep.map import reconcile

from .budget_bench import _number
from .near_trip import turn_at_target
from .stationary_amcl import check_grid, convergence, planar, raster
from .destinations import Proposal


@dataclass(frozen=True, init=False)
class F75Pair:
    """Freeze the last converged map pose once, including its original heading."""
    map_yaml: Path
    radius_m: float
    revision: str
    home: tuple
    forward: tuple

    def __init__(self):
        raise TypeError('capture a live HOME')

    @classmethod
    def capture(cls, map_yaml, grid, seed, samples, *, amcl_gid, started_ns, now_ns, radius_m):
        """The local owner supplies pinned map_server grid and stationary AMCL window."""
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from amr_navigation.near_goal import Grid, plan
        from .field_inputs import _source, _stamp

        if not _number(radius_m) or radius_m <= 0 or len(samples) != 5:
            raise ValueError('expected measured radius and five live poses')
        poses = []
        for msg, gid in samples:
            _source(msg, PoseWithCovarianceStamped, gid, amcl_gid, now_ns, now_ns)
            if msg.header.frame_id != 'map' or not 0 <= msg.header.stamp.nanosec < 10**9:
                raise ValueError('invalid AMCL sample')
            p = msg.pose.pose
            poses.append(dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                              pose=planar(p.position, p.orientation),
                              variance=[float(msg.pose.covariance[i]) for i in (0, 7, 35)]))
        _stamp(samples[-1][0].header, now_ns, now_ns)
        # started_ns is sampled by the local owner after the stationary seed,
        # never inferred from the messages. Only the final pose must be live.
        if (type(started_ns) is not int or not 0 < started_ns < poses[0]['stamp_ns']
                or convergence(seed, poses)['problems']):
            raise ValueError('HOME not converged')
        name = Path(map_yaml).resolve(strict=True)
        hashes, geometry, cells = raster(name)
        check_grid(grid, geometry, cells)
        home = poses[-1]['pose']
        points, corridor = plan(Grid(name), *home, radius=radius_m)
        if corridor['problems'] or hashes != raster(name)[0]:
            raise ValueError('unsafe or changed F75 corridor')
        target = turn_at_target(tuple(points['F75'][k] for k in ('x', 'y', 'yaw')))
        obj = object.__new__(cls)
        for key, value in dict(map_yaml=name, home=home, forward=target, radius_m=radius_m).items():
            object.__setattr__(obj, key, value)
        object.__setattr__(obj, 'revision', obj._identity(hashes))
        return obj

    def waypoint_bytes(self):
        return b'HOME/F75\0' + struct.pack('!7d', *self.home, *self.forward, self.radius_m)

    def _identity(self, hashes):
        return reconcile.map_revision(dict(map_yaml=hashes[0], image=hashes[1],
                                           waypoints_yaml=sha256(self.waypoint_bytes()).hexdigest()))

    def load(self, revision):
        if revision != self.revision or self._identity(raster(self.map_yaml)[0]) != revision:
            raise ValueError('map or temporary targets changed')
        return dict(HOME=self.home, F75=self.forward)


class DirectLeg:
    """Local console. The same ledger and driver arbitrate each separate goal."""

    def __init__(self, owner, revision):
        self._owner, self._revision = owner, revision
        self._proposal = None
        self._used = False

    def request(self, waypoint):
        if (self._used or self._proposal or waypoint not in ('F75', 'HOME')
                or not self._owner.can_preview(waypoint)):
            raise ValueError('direct leg unavailable')
        self._proposal = Proposal(uuid4().hex, waypoint, self._revision)
        return self._proposal

    def pending(self):
        return self._proposal

    def grant_and_submit(self, proposal, grant, **plan):
        if self._used or self._proposal is None or proposal != self._proposal:
            raise ValueError('no matching direct leg')
        self._proposal, self._used = None, True
        grant(proposal.command_id, proposal.waypoint_id, **plan)
        return self._owner.submit(proposal.command_id, proposal.waypoint_id, self._revision)
