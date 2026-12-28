"""Summarize arrival (stop) error by target and approach. [초안-팀합의필요]

python3 -m amr_navigation.stop_error FILLED.csv [--pos 0.08 --yaw 0.10]

Fill a private copy of ``config/stop_error_sheet.template.csv`` outside the
repository. One row per arrival. Leave a cell empty when it was not measured;
nothing is estimated for it.

- ``target``: HOME, S1, S2, G1 or G2. ``approach``: free label for the start
  side (e.g. ``from_west``); ``approach_bearing_deg``: direction the robot comes
  from, map +X = 0, CCW positive.
- ``amcl_*``: final /amcl_pose minus the goal in the map frame (x, y in m, yaw
  in rad). This is the robot's own estimate, not an independent measurement.
- ``tape_*``: independent floor measurement from the taped target cross to the
  marked base_footprint centre, in the target frame: forward along the target
  heading, left to its left (m). ``tape_dyaw_deg``: robot heading minus the
  floor arrow, CCW positive.
- ``settle_s``: goal SUCCEEDED to two seconds of measured stop.
  ``extra_turns``: visible back-and-forth heading corrections before stopping.
"""
import csv
import json
import math
import sys

TARGETS = ('HOME', 'S1', 'S2', 'G1', 'G2')
NUMERIC = ('approach_bearing_deg', 'amcl_dx_m', 'amcl_dy_m', 'amcl_dyaw_rad', 'tape_forward_m',
           'tape_left_m', 'tape_dyaw_deg', 'settle_s', 'extra_turns')
REQUIRED = ('run_id', 'date', 'target', 'approach', 'goal_uuid', 'result')


def _num(row, key):
    text = (row.get(key) or '').strip()
    if not text:
        return None
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f'{row.get("run_id")}: {key} not finite')
    return value


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def load(path):
    rows, seen = [], set()
    with open(path, encoding='utf-8-sig', newline='') as f:
        for row in csv.DictReader(f):
            if not any((v or '').strip() for v in row.values()):
                continue
            for key in REQUIRED:
                if not (row.get(key) or '').strip():
                    raise ValueError(f'row {len(rows) + 1}: {key} empty')
            if row['target'] not in TARGETS:
                raise ValueError(f'{row["run_id"]}: unknown target {row["target"]}')
            if row['run_id'] in seen:
                raise ValueError(f'duplicate run_id {row["run_id"]}')
            seen.add(row['run_id'])
            rows.append({**{k: row[k].strip() for k in REQUIRED},
                         **{k: _num(row, k) for k in NUMERIC}})
    return rows


def _stats(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return dict(n=len(values), mean=round(sum(values) / len(values), 4), max=round(max(values), 4))


def summarize(rows, pos_limit=0.08, yaw_limit=0.10):
    groups = {}
    for row in rows:
        groups.setdefault((row['target'], row['approach']), []).append(row)
    out = []
    for (target, approach), items in sorted(groups.items()):
        tape_pos, tape_yaw, amcl_pos, amcl_yaw, gap, over = [], [], [], [], [], []
        for r in items:
            tp = (math.hypot(r['tape_forward_m'], r['tape_left_m'])
                  if r['tape_forward_m'] is not None and r['tape_left_m'] is not None else None)
            ty = abs(math.radians(r['tape_dyaw_deg'])) if r['tape_dyaw_deg'] is not None else None
            ap = (math.hypot(r['amcl_dx_m'], r['amcl_dy_m'])
                  if r['amcl_dx_m'] is not None and r['amcl_dy_m'] is not None else None)
            ay = abs(_wrap(r['amcl_dyaw_rad'])) if r['amcl_dyaw_rad'] is not None else None
            tape_pos.append(tp), tape_yaw.append(ty), amcl_pos.append(ap), amcl_yaw.append(ay)
            if tp is not None and ap is not None:
                gap.append(abs(tp - ap))
            if r['result'] != 'SUCCEEDED':
                over.append(f'{r["run_id"]}: {r["result"]}')
            elif tp is None or ty is None:
                over.append(f'{r["run_id"]}: tape 미측정')
            elif tp > pos_limit or ty > yaw_limit:
                over.append(f'{r["run_id"]}: {tp:.3f} m / {ty:.3f} rad')
        bearings = sorted({r['approach_bearing_deg'] for r in items
                           if r['approach_bearing_deg'] is not None})
        out.append(dict(target=target, approach=approach, runs=len(items), bearings_deg=bearings,
                        succeeded=sum(r['result'] == 'SUCCEEDED' for r in items),
                        tape_pos_m=_stats(tape_pos), tape_yaw_rad=_stats(tape_yaw),
                        amcl_pos_m=_stats(amcl_pos), amcl_yaw_rad=_stats(amcl_yaw),
                        tape_vs_amcl_pos_gap_m=_stats(gap),
                        settle_s=_stats([r['settle_s'] for r in items]),
                        extra_turns=_stats([r['extra_turns'] for r in items]),
                        outside_or_unmeasured=over))
    return dict(limits=dict(pos_m=pos_limit, yaw_rad=yaw_limit), groups=out)


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description='Summarize stop error by target and approach.')
    parser.add_argument('csv')
    parser.add_argument('--pos', type=float, default=0.08)
    parser.add_argument('--yaw', type=float, default=0.10)
    a = parser.parse_args(argv)
    print(json.dumps(summarize(load(a.csv), a.pos, a.yaw), ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
