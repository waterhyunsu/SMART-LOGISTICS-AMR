"""로컬 지도에서 정차 중심과 방향을 고르는 오프라인 HTML을 만든다."""
import argparse
import base64
import hashlib
import json
import math
import os
from fractions import Fraction
from pathlib import Path

from .check_map import INPUT_ERRORS, cell_state, grid_index, map_geometry, number, open_map


IDS = ("HOME", "S1", "S2", "G1", "G2")
STATES = ("자유", "점유", "미확인")
EXAMPLE = Path(__file__).resolve().parents[2] / "classroom_sim/2026-12-14/planning/maps/board_detour.yaml"


def centres(origin, step, ros_step, count):
    """Expose only cell centres that project back identically in both grids."""
    offset, half = Fraction(str(origin)), Fraction(str(step)) / 2
    values = []
    for i in range(count):
        x = float(offset + (2 * i + 1) * half)
        if grid_index(x, origin, step) != i or math.floor((x - origin) / ros_step) != i:
            raise ValueError("셀 중심이 ROS 지도와 일치하지 않습니다")
        values.append(x)
    return values


def restore(path, draft, xs, ys, mask):
    def unique(pairs):
        obj = dict(pairs)
        if len(obj) != len(pairs):
            raise ValueError("초안에 중복 키가 있습니다")
        return obj

    saved = json.loads(path.read_bytes(), object_pairs_hook=unique)
    if not isinstance(saved, dict) or saved.get("motion_authorized") is not False:
        raise ValueError("지점 초안 형식이 아닙니다")
    points = saved.pop("candidates", None)
    if saved != draft or not isinstance(points, dict) or not points.keys() <= set(IDS):
        raise ValueError("지도 원본 또는 초안 형식이 다릅니다")
    used = set()
    for name, pose in points.items():
        if not isinstance(pose, dict) or set(pose) != {"x_m", "y_m", "yaw_rad"}:
            raise ValueError(f"{name}의 위치와 방향을 확인하세요")
        try:
            u = xs.index(number(pose["x_m"]))
            v = ys.index(number(pose["y_m"]))
        except ValueError as exc:
            raise ValueError(f"{name}이 지도 셀 중심에 없습니다") from exc
        if abs(number(pose["yaw_rad"])) > math.pi or mask[v * len(xs) + u] or (u, v) in used:
            raise ValueError(f"{name}의 셀 또는 방향이 유효하지 않습니다")
        used.add((u, v))
    return points


def load_draft(source, previous=None):
    """Read only. A draft is never evidence for a field handoff."""
    with open_map(source) as (meta, image, raw, pgm):
        x0, y0, step, ros_step = map_geometry(meta)
        xs = centres(x0, step, ros_step, image.width)
        ys = centres(y0, step, ros_step, image.height)[::-1]
        lookup = [STATES.index(cell_state(meta, p)) for p in range(256)]
        mask = image.point(lookup).tobytes()

    draft = {
        "schema": "moveit.destination-draft.v1",
        "frame": "map",
        "motion_authorized": False,
        "source_sha256": {"map_yaml": hashlib.sha256(raw).hexdigest(),
                          "image": hashlib.sha256(pgm).hexdigest()},
    }
    draft["candidates"] = restore(previous, draft, xs, ys, mask) if previous else {}
    # Keep paths, arbitrary YAML fields and raw comments out of the self-contained page.
    return {
        "draft": draft, "x": xs, "y": ys, "step": step, "ids": IDS,
        "mask": base64.b64encode(mask).decode("ascii"),
        "example": source.resolve() == EXAMPLE,
    }


def generate(source, output, previous=None):
    repo = Path(__file__).resolve().parents[3]
    resolved = output.resolve()
    # Other checkouts may have a .git file (linked worktree) or directory.
    if (output.suffix.lower() != ".html" or resolved.is_relative_to(repo)
            or any((parent / ".git").exists() for parent in resolved.parents)):
        raise ValueError("저장소 밖의 새 .html 파일을 지정하세요")
    data = load_draft(source, previous)
    template = Path(__file__).with_name("draft_points.html").read_text(encoding="utf-8")
    html = template.replace("/*MAP_DATA*/ null", json.dumps(data, allow_nan=False))
    fd = os.open(output, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as page:
        page.write(html)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--map", type=Path)
    source.add_argument("--sim-example", action="store_true")
    parser.add_argument("--draft", type=Path, help="같은 지도에서 내려받은 초안 JSON")
    parser.add_argument("output", type=Path, help="저장소 밖의 새 HTML")
    args = parser.parse_args()
    try:
        generate(EXAMPLE if args.sim_example else args.map, args.output, args.draft)
    except INPUT_ERRORS as exc:
        parser.exit(1, f"초안 생성 보류 · {exc}\n")
    print("브라우저로 HTML을 여세요. 지도와 초안은 비공개로 보관하세요.")


if __name__ == "__main__":
    main()
