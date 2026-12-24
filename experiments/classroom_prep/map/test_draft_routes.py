import json
import math

import pytest

from experiments.path_planner.scripts.bench_core import load_scenarios
from .draft_points import IDS, load_draft
from .draft_routes import prepare
from experiments.classroom_prep.real_field.bench_navigator import _draft_points


def test_export_preserves_source_units_and_is_not_a_handoff(tmp_path):
    source = tmp_path / "test.yaml"
    source.write_text("image: test.pgm\nresolution: 0.5\norigin: [0, 0, 0]\nnegate: 0\n"
                      "free_thresh: 0.2\noccupied_thresh: 0.65\n")
    image = tmp_path / "test.pgm"
    image.write_bytes(b"P5\n5 2\n255\n" + bytes([254]*10))
    draft = load_draft(source)["draft"]
    path = tmp_path / "draft.json"
    dest = tmp_path / "private"
    path.write_text(json.dumps(draft))
    with pytest.raises(ValueError):
        prepare(source, path, dest)
    with pytest.raises(ValueError):
        _draft_points(source, path)
    assert not dest.exists()
    draft["candidates"] = {k: dict(x_m=.25 + .5*i, y_m=.25, yaw_rad=-math.pi/2)
                           for i, k in enumerate(IDS)}
    path.write_text(json.dumps(draft))
    assert _draft_points(source, path)["G2"] == (2.25, .25, -math.pi/2)
    prepare(source, path, dest)
    assert not dest.stat().st_mode & 0o077
    assert not any(p.stat().st_mode & 0o077 for p in dest.iterdir())
    assert (dest / "test.pgm").read_bytes() == image.read_bytes()
    assert not (dest / "waypoints.yaml").exists()
    scenario = load_scenarios(dest / "scenario.yaml")
    assert len(scenario.runs) == 20
    assert "-90.0" in (dest / "scenario.yaml").read_text()
    overlay = json.loads((dest / "stops.json").read_text())
    assert overlay["revision"].startswith("draft-")
    assert overlay["motion_authorized"] is False
    assert overlay["stops"]["G2"] == dict(x=2.25, y=.25)
    with pytest.raises(FileExistsError):
        prepare(source, path, dest)
    image.write_bytes(image.read_bytes()[:-1] + b"\x00")
    with pytest.raises(ValueError):
        prepare(source, path, tmp_path / "mismatch")
