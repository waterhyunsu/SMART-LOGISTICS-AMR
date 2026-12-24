"""Export a private, non-actuating planner scenario and E display overlay."""
import argparse
import hashlib
from itertools import combinations
import json
import math
import os
from pathlib import Path

import yaml

from .check_map import open_map
from .draft_points import IDS, load_draft


def _write(path, data):
    fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    with os.fdopen(fd, "wb") as out:
        out.write(data)


def prepare(source, previous, output):
    dest = output.resolve()
    if dest.is_relative_to(Path(__file__).resolve().parents[3]) or any(
            (p / ".git").exists() for p in dest.parents):
        raise ValueError("choose a new private directory outside the repository")
    draft = load_draft(source, previous)["draft"]
    points = draft["candidates"]
    if set(points) != set(IDS):
        raise ValueError("five points required")
    with open_map(source) as (meta, _, raw, pgm):
        if draft["source_sha256"] != {"map_yaml": hashlib.sha256(raw).hexdigest(),
                                      "image": hashlib.sha256(pgm).hexdigest()}:
            raise ValueError("map changed during export")
    scenario = {
        "scenario_set": "classroom_draft_only",
        "motion_authorized": False,
        "map": {"name": "draft", "yaml": "map.yaml", "frame_id": "map"},
        "points": {k: [p["x_m"], p["y_m"], math.degrees(p["yaw_rad"])]
                   for k, p in points.items()},
        "pairs": [{"id": f"{a}-{b}", "from": a, "to": b, "reverse": True, "expect": "success"}
                  for a, b in combinations(IDS, 2)],
    }
    overlay = {
        "source": "DRAFT · display only",
        "motion_authorized": False,
        "revision": "draft-" + hashlib.sha256(json.dumps(draft, sort_keys=True).encode()).hexdigest(),
        "stops": {k: {"x": p["x_m"], "y": p["y_m"]} for k, p in points.items()},
    }
    dest.mkdir(mode=0o700)
    _write(dest / meta["image"], pgm)
    _write(dest / "map.yaml", raw)
    _write(dest / "stops.json", json.dumps(overlay, ensure_ascii=False, indent=2).encode())
    _write(dest / "scenario.yaml", yaml.safe_dump(scenario, sort_keys=False).encode())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("draft", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    prepare(args.map_yaml, args.draft, args.output)
