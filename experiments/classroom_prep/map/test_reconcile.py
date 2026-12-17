"""A checks the original files and independent B and D handoffs offline."""
import json
from shutil import copyfile

import pytest

from . import check_map, prepare_pair
from .reconcile import main, map_revision, reconcile


SIM = prepare_pair.SIM
MAP = SIM / "maps/board_detour.yaml"
POINTS = SIM / "waypoints.yaml"
REVISION = "1676c0a6e9ffdfc8a95bd4a1eaf9be81d63c3f96b215bb34ca7490a4714f5909"


@pytest.fixture
def handoff(tmp_path):
    pair = tmp_path / "B"
    d_report = tmp_path / "D.json"
    prepare_pair.prepare(MAP, POINTS, pair, sim_example=True)
    d_report.write_text(json.dumps(check_map.check(MAP, POINTS)))
    return pair, d_report


def test_sim_example_reports_file_identity_only(handoff, capsys):
    main(["--sim-example", *map(str, handoff)])
    result = json.loads(capsys.readouterr().out)
    assert result["map_revision"] == REVISION
    assert result["input_source"] == "SIM_EXAMPLE"
    assert result["planner_id"] == "NavFnDijkstra"
    assert result["directions"] == ["fwd", "rev"]
    assert result["planning_performed"] is False
    assert result["motion_authorized"] is False


def test_local_files_require_their_own_handoff_even_for_identical_bytes(tmp_path, capsys):
    pair, d_report = tmp_path / "pair", tmp_path / "D.json"
    prepare_pair.prepare(MAP, POINTS, pair, sim_example=False)
    d_report.write_text(json.dumps(check_map.check(MAP, POINTS)))
    with pytest.raises(SystemExit) as exit_code:
        main(["--sim-example", str(pair), str(d_report)])
    assert exit_code.value.code == 1 and not capsys.readouterr().out
    main(["--files", str(MAP), str(POINTS), str(pair), str(d_report)])
    result = json.loads(capsys.readouterr().out)
    assert result["input_source"] == "LOCAL_FILES"
    assert result["map_revision"] == REVISION
    assert result["motion_authorized"] is False


def test_revision_is_bound_to_all_three_digest_roles():
    hashes = check_map.check(MAP, POINTS)["sha256"]
    assert map_revision(dict(reversed(hashes.items()))) == REVISION
    for key in hashes:
        assert map_revision({**hashes, key: "a" * 64}) != REVISION
    for invalid in ("A" * 64, "a" * 63, "z" * 64, 0, None):
        with pytest.raises(ValueError):
            map_revision({**hashes, "image": invalid})
    with pytest.raises(ValueError):
        map_revision({**hashes, "unrelated": "a" * 64})
    with pytest.raises(ValueError):
        map_revision({"map_yaml": hashes["map_yaml"]})


@pytest.mark.parametrize("name", ["board_detour.yaml", "board_detour.pgm", "waypoints.yaml"])
def test_b_and_d_agree_but_inspected_sources_have_changed(tmp_path, name):
    for path in (MAP, MAP.with_suffix(".pgm"), POINTS):
        copyfile(path, tmp_path / path.name)
    files = (tmp_path / MAP.name, tmp_path / POINTS.name)
    pair, d_report = tmp_path / "pair", tmp_path / "D.json"
    prepare_pair.prepare(*files, pair, sim_example=False)
    d_report.write_text(json.dumps(check_map.check(*files)))
    path = tmp_path / name
    if path.suffix == ".pgm":
        pixels = bytearray(path.read_bytes())
        pixels[-1] ^= 1
        path.write_bytes(pixels)
    else:
        path.write_bytes(path.read_bytes() + b"\n")
    check_map.check(*files)  # Each file still passes D's cell checks.
    with pytest.raises(ValueError):
        reconcile(pair, d_report, files=files)


@pytest.mark.parametrize(("owner", "key", "value"), [
    ("B", "algorithm", "astar"),
    ("B", "config_version", "stale"),
    ("B", "planning_performed", True),
    ("B", "sha256", {}),
    ("D", "sha256", {}),
    ("D", "motion_authorized", 0),
    ("D", "file_check", "PENDING"),
    ("D", "pixel_from_top_left", {"S1": [0, 0]}),
])
def test_untrusted_report_does_not_certify_pair(handoff, owner, key, value):
    pair, d_report = handoff
    path = pair / "check.json" if owner == "B" else d_report
    data = json.loads(path.read_text())
    data[key] = value
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        reconcile(pair, d_report)


@pytest.mark.parametrize(("filename", "old", "new"), [
    ("map.yaml", b"0.05", b"0.06"),
    ("board_detour.pgm", b"", b"x"),
    ("scenario.yaml", b"reverse: true", b"reverse: false"),
    ("scenario.yaml", b"3.45", b"3.46"),
    ("results.template.csv", b"rev,", b"fwd,"),
    ("results.template.csv", b",,,,,", b",10,,,,"),
])
def test_reports_cannot_mask_modified_b_files(handoff, filename, old, new):
    pair, d_report = handoff
    path = pair / filename
    contents = path.read_bytes()
    assert old in contents
    path.write_bytes(contents.replace(old, new, 1))
    with pytest.raises(ValueError, match=filename):
        reconcile(pair, d_report)


def test_duplicate_json_keys_fail_cli_without_a_revision(handoff, capsys):
    pair, d_report = handoff
    d_report.write_text('{"motion_authorized":true,' + d_report.read_text()[1:])
    with pytest.raises(SystemExit) as exit_code:
        main(["--sim-example", str(pair), str(d_report)])
    output = capsys.readouterr()
    assert exit_code.value.code == 1 and not output.out
    assert "보류" in output.err and "Traceback" not in output.err
