"""정지 기록에서만 거리 밴드 민감도를 집계한다. 스캔과 정지 입력은 보존한다."""
import argparse
from collections import Counter
import json
from pathlib import Path

from .field import NEAR_M
from .occlusion import wrap
from .recurring import _POST_BANDS_1228, post_offset_mm_1228
from .stationary_posts import _read


WIDTHS = (0, 1, 2, 3, 5)


def load_scans(path):
    data = json.loads(Path(path).read_text())
    rows = data['scans'] if isinstance(data, dict) else data
    frames = []
    previous = None
    for row in rows:
        scan, stamp = _read(row)
        if previous is not None and (stamp is None or stamp <= previous):
            raise ValueError('스캔 시각 역전 또는 중복')
        if frames and previous is None and stamp is not None:
            raise ValueError('일부 시각 누락')
        frames.append(scan)
        previous = stamp
    if not frames:
        raise ValueError('빈 기록')
    return frames


def _band(angle):
    for name, start, end, _, _ in _POST_BANDS_1228:
        if start <= angle <= end:
            return f'{name}_{start}_{end}'
    return 'other'


def _matches(offset, width, symmetric):
    return offset is not None and (-width if symmetric else 0) <= offset <= width


def compare(scans):
    """반사점 수와 해당 점이 하나 이상 있는 스캔 수를 분리한다."""
    frames = []
    for scan in scans:
        hits = []
        for i, distance in enumerate(scan.ranges):
            if 0 < distance <= NEAR_M:
                angle = round(wrap(scan.angle(i)))
                hits.append((_band(angle), post_offset_mm_1228(angle, round(distance*1000))))
        frames.append(hits)
    if not frames:
        raise ValueError('빈 기록')
    results = {}
    for symmetric in (False, True):
        for width in WIDTHS:
            counts = {'all': Counter()}
            for hits in frames:
                seen = set()
                residual = set()
                for band, offset in hits:
                    for key in ('all', band):
                        row = counts.setdefault(key, Counter())
                        row['raw_points'] += 1
                        seen.add(key)
                        if not _matches(offset, width, symmetric):
                            row['residual_points'] += 1
                            residual.add(key)
                        elif offset < 0:
                            row['closer_added'] += 1
                        elif offset > 0:
                            row['farther_added'] += 1
                for key in seen:
                    counts[key]['raw_frames'] += 1
                for key in residual:
                    counts[key]['residual_frames'] += 1
            fields = ('raw_points', 'raw_frames', 'closer_added', 'farther_added',
                      'residual_points', 'residual_frames')
            label = 'symmetric' if symmetric else 'outer'
            results[f'{label}_{width}'] = {
                key: {field: row[field] for field in fields} for key, row in counts.items()}
    return {'frames': len(frames), 'comparisons': results}


def target_overlap(scans, centre_m, *, replay_mm=None):
    """기록된 상자 거리대의 각 광선을 그대로 쓰거나 가상의 근거리에서 비교한다."""
    frames = []
    for scan in scans:
        hits = []
        for i, distance in enumerate(scan.ranges):
            angle = wrap(scan.angle(i))
            if -75 <= angle <= -52 and abs(distance - centre_m) <= .14 + 1e-7:
                mm = round(distance * 1000) if replay_mm is None else replay_mm
                hits.append(post_offset_mm_1228(round(angle), mm))
        frames.append(hits)
    result = {'points': sum(map(len, frames)), 'frames': sum(map(bool, frames))}
    for symmetric in (False, True):
        for width in WIDTHS:
            losses = [sum(_matches(d, width, symmetric) for d in frame) for frame in frames]
            label = 'symmetric' if symmetric else 'outer'
            result[f'{label}_{width}'] = {
                'overlap_points': sum(losses),
                'lost_frames': sum(n == len(f) and bool(f) for n, f in zip(losses, frames))}
    return result


def published_target_bounds():
    """FIELD.md의 거리 범위만으로 가능한 겹침을 검사한다. 원본 재생과 분리한다."""
    intervals = {'far': (1010, 1290), 'near': (610, 890), 'synthetic_250': (250, 250)}
    return {
        width: {
            name: any(lo <= end + width and hi >= start - width
                      for _, _, _, start, end in _POST_BANDS_1228)
            for name, (lo, hi) in intervals.items()}
        for width in WIDTHS}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('captures', nargs='+', type=Path)
    parser.add_argument('--box', nargs=4, type=Path, metavar=('BEFORE', 'FAR', 'NEAR', 'AFTER'))
    args = parser.parse_args()
    paths = args.captures + (args.box or [])
    if len(set(p.resolve() for p in paths)) != len(paths):
        parser.error('중복 기록')
    windows = [load_scans(p) for p in args.captures]
    result = {'possible_overlap_from_published_ranges': published_target_bounds(),
              'windows': [compare(w) for w in windows],
              'combined': compare(scan for w in windows for scan in w)}
    if args.box:
        before, far, near, after = map(load_scans, args.box)
        for name, scans, centre in [('far', far, 1.15), ('near', near, .75)]:
            result[name] = {
                'before': target_overlap(before, centre),
                'during': target_overlap(scans, centre),
                'after': target_overlap(after, centre),
                'synthetic_250': target_overlap(scans, centre, replay_mm=250),
                'synthetic_154': target_overlap(scans, centre, replay_mm=154)}
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
