"""B의 플래너 비교 스크립트가 읽는 HOME ↔ S1 양식만 준비한다."""
import argparse
import csv
import json
import math
from pathlib import Path

import yaml

from experiments.path_planner.scripts import bench_core as bench

from .check_map import INPUT_ERRORS, inspect_files


BENCH = Path(bench.__file__).resolve().parents[1]
PARAMS = BENCH / "config/navfn_compare.yaml"
SIM = BENCH.parent / "classroom_sim/2026-12-14/planning"


def make_scenario(waypoints, map_name):
    points = {}
    for name in ("HOME", "S1"):
        pose = waypoints[name]
        yaw_deg = math.degrees(pose["yaw"])
        if not math.isfinite(yaw_deg):
            raise ValueError(f"{name}의 방향을 도 단위로 변환할 수 없습니다")
        points[name] = [pose["x"], pose["y"], yaw_deg]
    return {
        "scenario_set": "classroom_home_s1",
        "map": {"name": map_name, "yaml": "map.yaml", "frame_id": "map"},
        "points": points,
        # The bench requires a hypothesis. No path has been requested.
        "pairs": [{"id": "HOME-S1", "from": "HOME", "to": "S1", "reverse": True, "expect": "success"}],
    }


def prepare(map_yaml, waypoints_yaml, output, *, sim_example):
    report, points, raw_map, image_name, image = inspect_files(map_yaml, waypoints_yaml)
    configs = bench.load_planner_configs(PARAMS)
    bench.check_comparison_pair(configs)
    planner = next(cfg for cfg in configs if cfg.algorithm == "dijkstra")
    scenario = make_scenario(points, map_yaml.stem)
    output.mkdir()
    (output / "map.yaml").write_bytes(raw_map)
    (output / image_name).write_bytes(image)
    path = output / "scenario.yaml"
    path.write_text(yaml.safe_dump(scenario, sort_keys=False, allow_unicode=True), encoding="utf-8")

    # Re-read with B's loader so the units, direction labels and version IDs agree.
    loaded = bench.load_scenarios(path)
    bench.map_info(loaded.map_yaml)
    common = {
        "scenario_set": loaded.name,
        "scenario_version": bench.scenario_version(loaded.path),
        "config_version": bench.config_version(PARAMS),
        "map_version": bench.map_version(loaded.map_name, loaded.map_yaml),
        "planner_id": planner.planner_id,
        "algorithm": planner.algorithm,
    }
    with (output / "results.template.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=bench.TRIAL_FIELDS)
        writer.writeheader()
        for run in loaded.runs:
            writer.writerow({
                **common, "scenario_id": run.run_id, "pair_id": run.pair_id,
                "direction": run.direction, "expected": run.expect,
                "start_x": run.start.x, "start_y": run.start.y, "start_yaw_deg": run.start.yaw_deg,
                "goal_x": run.goal.x, "goal_y": run.goal.y, "goal_yaw_deg": run.goal.yaw_deg,
            })

    report.update(common, planning_performed=False, use_astar=planner.params["use_astar"],
                  input_source="SIM_EXAMPLE" if sim_example else "LOCAL_FILES")
    text = json.dumps(report, ensure_ascii=False, indent=2)
    (output / "check.json").write_text(text + "\n", encoding="utf-8")
    return text


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--sim-example", action="store_true", help="#40 우회 지도와 모의 지점")
    source.add_argument("--files", nargs=2, type=Path, metavar=("MAP_YAML", "WAYPOINTS_YAML"))
    parser.add_argument("output", type=Path, help="새로 만들 폴더")
    args = parser.parse_args(argv)
    files = (SIM / "maps/board_detour.yaml", SIM / "waypoints.yaml") if args.sim_example else args.files
    try:
        print(prepare(*files, args.output, sim_example=args.sim_example))
    except INPUT_ERRORS as exc:
        parser.exit(1, f"양식 생성 보류 · {exc}\n")


if __name__ == "__main__":
    main()
