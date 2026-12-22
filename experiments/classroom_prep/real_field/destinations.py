"""Read D's private destination handoff without issuing commands or writing a DB."""
from dataclasses import dataclass
import math
from pathlib import Path

from experiments.classroom_prep.map import check_map, reconcile


@dataclass(frozen=True)
class FieldFiles:
    map_yaml: Path
    waypoints: Path
    pair: Path
    d_report: Path

    def load(self, revision):
        """Bind poses to the validated bytes, never to a later unverified reread."""
        inputs = self.map_yaml, self.waypoints
        for path in (*inputs, self.d_report, self.pair / 'check.json'):
            if path.is_symlink() or not path.is_file():
                raise ValueError('missing or indirect field input')
        if self.pair.is_symlink():
            raise ValueError('indirect field handoff')
        checked = reconcile.reconcile(self.pair, self.d_report, files=inputs)
        if checked['input_source'] != 'LOCAL_FILES' or revision != checked['map_revision']:
            raise ValueError('unverified field revision')
        inspected, poses, *_ = check_map.inspect_files(*inputs)
        if inspected['sha256'] != checked['sha256']:
            raise ValueError('field inputs changed during handoff')
        # check_map has already checked finite numbers and both grid resolutions.
        if any(abs(p['yaw']) > math.pi for p in poses.values()):
            raise ValueError('expected map yaw in radians in [-pi, pi]')
        return {key: tuple(poses[key][axis] for axis in ('x', 'y', 'yaw'))
                for key in ('HOME', 'S1')}
