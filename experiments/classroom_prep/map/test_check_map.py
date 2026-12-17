"""Offline map file checks. Coordinates are metres in the map frame."""
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import pytest

from experiments.path_planner.scripts import bench_core as bench

from .check_map import check


@pytest.fixture
def maps(tmp_path):
    # Top row: occupied, unknown, free. Bottom row: all free.
    (tmp_path / "map.pgm").write_bytes(b"P5\n3 2\n255\n" + bytes([0, 205, 254, 254, 254, 254]))
    meta = tmp_path / "map.yaml"
    meta.write_text(
        "image: map.pgm\nresolution: 0.5\norigin: [-1, -1, 0]\nnegate: 0\n"
        "free_thresh: 0.196\noccupied_thresh: 0.65\n"
    )
    stops = tmp_path / "waypoints.yaml"
    stops.write_text(
        "frame_id: map\nwaypoints:\n  HOME: {x: -0.75, y: -0.75, yaw: 0}\n"
        "  S1: {x: 0.25, y: -0.25, yaw: 0}\n"
    )
    return meta, stops


def replace(path, text, replacement):
    contents = path.read_text()
    assert text in contents
    path.write_text(contents.replace(text, replacement))


def test_origin_y_flip_and_source_hashes(maps):
    meta, stops = maps
    report = check(meta, stops)
    assert report["pixel_from_top_left"] == {"HOME": (0, 1), "S1": (2, 0)}
    assert not report["motion_authorized"]
    inputs = {"map_yaml": meta, "image": meta.with_suffix(".pgm"), "waypoints_yaml": stops}
    for key, path in inputs.items():
        assert report["sha256"][key] == hashlib.sha256(path.read_bytes()).hexdigest()
    replace(stops, "yaw: 0", "yaw: 0.04")
    assert check(*maps)["sha256"]["waypoints_yaml"] != report["sha256"]["waypoints_yaml"]


@pytest.mark.parametrize(("pose", "reason"), [
    ("x: -0.75, y: -0.25, yaw: 0", "점유"),
    ("x: -0.25, y: -0.25, yaw: 0", "미확인"),
    ("x: 0.5, y: -0.25, yaw: 0", "범위"),
    ("x: -0.8, y: -0.7, yaw: 0", "같은 셀"),
    ("x: 0, x: 1, y: -0.25, yaw: 0", "중복"),
    ("x: 0.25, y: -0.25, yaw: .nan", "숫자"),
    ("x: 0.25, y: -0.25, yaw: true", "숫자"),
    ("x: 0.25, y: -0.25, yaw: null", "숫자"),
    ("x: 0.25, y: -0.25, yaw: .inf", "숫자"),
])
def test_invalid_point(maps, pose, reason):
    replace(maps[1], "x: 0.25, y: -0.25, yaw: 0", pose)
    with pytest.raises(ValueError, match=reason):
        check(*maps)


def test_missing_target(maps):
    with pytest.raises(ValueError):
        check(*maps, target="S2")


def test_extra_stop_cannot_reuse_another_cell(maps):
    stops = maps[1]
    stops.write_text(stops.read_text() + "  S2: {x: 0.15, y: -0.15, yaw: 2}\n")
    with pytest.raises(ValueError, match="같은 셀"):
        check(*maps)


@pytest.mark.parametrize("origin", ["[-1, -1, 1]", "{-1: x, -2: y, 0: yaw}"])
def test_unsupported_origin(maps, origin):
    replace(maps[0], "[-1, -1, 0]", origin)
    with pytest.raises(ValueError, match="원점"):
        check(*maps)


def test_reject_nonportable_image_path(maps):
    meta = maps[0]
    replace(meta, "map.pgm", str(meta.with_suffix(".pgm")))
    with pytest.raises(ValueError, match="PGM"):
        check(*maps)


def test_negate_inverts_occupancy(maps):
    replace(maps[0], "negate: 0", "negate: 1")
    with pytest.raises(ValueError, match="점유"):
        check(*maps)


def test_decimal_right_edge_outside_even_if_float_rounds_down(maps):
    meta, stops = maps
    replace(meta, "0.5", "0.1")
    replace(meta, "[-1, -1, 0]", "[0, 0, 0]")
    replace(stops, "x: -0.75, y: -0.75", "x: 0.05, y: 0.05")
    replace(stops, "x: 0.25, y: -0.25", "x: 0.30, y: 0.05")
    with pytest.raises(ValueError, match="범위"):
        check(*maps)


def test_incomplete_template_fails_cli_without_traceback(maps):
    folder = Path(__file__).parent
    run = subprocess.run(
        [sys.executable, folder / "check_map.py", maps[0], folder / "waypoints.template.txt"],
        text=True, capture_output=True,
    )
    assert run.returncode == 1
    assert "보류" in run.stderr and "Traceback" not in run.stderr
    assert not run.stdout


def test_example_creates_two_unmeasured_dijkstra_rows(tmp_path):
    from .prepare_pair import main

    out = tmp_path / "sample"
    main(["--sim-example", str(out)])
    report = json.loads((out / "check.json").read_text())
    assert not report["planning_performed"] and not report["motion_authorized"]
    assert report["pixel_from_top_left"]["HOME"] == [46, 36]
    assert report["pixel_from_top_left"]["S1"] == [71, 36]
    assert report["use_astar"] is False

    scenarios = bench.load_scenarios(out / "scenario.yaml")
    assert bench.map_info(scenarios.map_yaml)["width"] == 102
    assert Path(scenarios.map_yaml).parent == out
    with (out / "results.template.csv").open() as f:
        reader = csv.DictReader(f)
        assert reader.fieldnames == bench.TRIAL_FIELDS
        rows = list(reader)
    assert [(r["direction"], r["start_x"], r["goal_x"]) for r in rows] == [
        ("fwd", "2.2", "3.45"), ("rev", "3.45", "2.2"),
    ]
    for r in rows:
        assert r["algorithm"] == "dijkstra" and r["planner_id"] == "NavFnDijkstra"
        assert r["map_version"] == bench.map_version(scenarios.map_name, scenarios.map_yaml)
        for key in ("planned_distance", "actual_distance", "planning_time", "plan_success", "run_mode"):
            assert r[key] == ""


def test_convert_radians_and_preserve_existing_output(maps, tmp_path):
    from .prepare_pair import main

    replace(maps[1], "-0.25, yaw: 0", "-0.25, yaw: 1.5707963267948966")
    out = tmp_path / "pair"
    args = ["--files", *map(str, maps), str(out)]
    main(args)
    fwd, rev = bench.load_scenarios(out / "scenario.yaml").runs
    assert fwd.goal.yaw_deg == rev.start.yaw_deg == 90.0
    assert fwd.start.yaw_deg == rev.goal.yaw_deg == 0.0
    (out / "results.template.csv").write_text("existing")
    with pytest.raises(SystemExit) as exc:
        main(args)
    assert exc.value.code != 0
    assert (out / "results.template.csv").read_text() == "existing"


def test_occupied_stop_does_not_generate_pair(maps, tmp_path):
    from .prepare_pair import main

    replace(maps[1], "x: 0.25", "x: -0.75")
    out = tmp_path / "pair"
    with pytest.raises(SystemExit) as exc:
        main(["--files", *map(str, maps), str(out)])
    assert exc.value.code != 0
    assert not out.exists()


@pytest.mark.parametrize(("s1", "cell", "shade", "reason"), [
    ("x: 0.10, y: 0.075", 1, 205, "미확인"),  # x: column 2 -> 1
    ("x: 0.125, y: 0.05", 5, 0, "점유"),    # y: row 0 -> 1
])
def test_float32_resolution_can_select_another_cell(maps, tmp_path, s1, cell, shade, reason):
    from .prepare_pair import main

    meta, stops = maps
    replace(meta, "0.5", "0.05")
    replace(meta, "[-1, -1, 0]", "[0, 0, 0]")
    replace(stops, "x: -0.75, y: -0.75", "x: 0.025, y: 0.025")
    replace(stops, "x: 0.25, y: -0.25", s1)
    raster = bytearray([254] * 6)
    raster[cell] = shade
    meta.with_suffix(".pgm").write_bytes(b"P5\n3 2\n255\n" + raster)
    with pytest.raises(ValueError, match=f"float32.*S1.*{reason}"):
        check(*maps)
    out = tmp_path / "pair"
    with pytest.raises(SystemExit) as exc:
        main(["--files", *map(str, maps), str(out)])
    assert exc.value.code != 0
    assert not out.exists()


def test_separate_cells_may_coincide_after_float32_rounding(maps):
    meta, stops = maps
    replace(meta, "0.5", "0.05")
    replace(meta, "[-1, -1, 0]", "[0, 0, 0]")
    replace(stops, "x: -0.75, y: -0.75", "x: 0.075, y: 0.025")
    replace(stops, "x: 0.25, y: -0.25", "x: 0.10, y: 0.025")
    with pytest.raises(ValueError, match="float32.*같은 셀"):
        check(*maps)


@pytest.mark.parametrize("raster", [
    # The extra LF becomes the first pixel and can shift an occupied S1 to a free cell.
    b"P5\r\n3 2\r\n255\r\n" + bytes([254, 254, 254, 254, 0, 254]),
    b"P5\n3 2\n100\n" + bytes([254] * 6),
    b"P2\n3 2\n255\n254 254 254 254 254 254 0\n",
])
def test_inconsistent_pgm_cannot_certify_a_waypoint(maps, tmp_path, raster):
    from .prepare_pair import main

    meta, stops = maps
    replace(stops, "x: 0.25, y: -0.25", "x: -0.25, y: -0.75")
    meta.with_suffix(".pgm").write_bytes(raster)
    with pytest.raises(ValueError, match="PGM"):
        check(meta, stops)
    out = tmp_path / "pair"
    with pytest.raises(SystemExit):
        main(["--files", *map(str, maps), str(out)])
    assert not out.exists()


@pytest.mark.parametrize("raster", [
    b"P5\n# comment\n3 2\n255\n" + bytes([10, 32, 254, 254, 0, 254]),
    b"P2\n3 2\n255\n10 32 254\n# bottom\n254 0 254\n",
])
def test_pgm_header_ends_before_the_first_pixel(maps, raster):
    meta, stops = maps
    meta.with_suffix(".pgm").write_bytes(raster)
    assert check(meta, stops)["pixel_from_top_left"]["S1"] == (2, 0)


def test_unrepresentable_degree_conversion_leaves_no_partial_output(maps, tmp_path):
    from .prepare_pair import main

    replace(maps[1], "yaw: 0", "yaw: 1.0e+308")
    out = tmp_path / "pair"
    with pytest.raises(SystemExit):
        main(["--files", *map(str, maps), str(out)])
    assert not out.exists()
