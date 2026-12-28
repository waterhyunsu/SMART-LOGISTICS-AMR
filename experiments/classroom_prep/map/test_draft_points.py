"""Offline draft selection uses map-frame cell centres, never surveyed poses."""
import json
import math

import pytest

from .check_map import check
from .draft_points import generate
from .prepare_pair import SIM


@pytest.fixture
def source(tmp_path):
    # Occupied, unknown, free above three free cells.
    (tmp_path / "map.pgm").write_bytes(b"P5\n3 2\n255\n" + bytes([0, 205, 254, 254, 254, 254]))
    path = tmp_path / "map.yaml"
    path.write_text(
        "image: map.pgm\nresolution: 0.5\norigin: [-1, -1, 0]\nnegate: 0\n"
        "free_thresh: 0.196\noccupied_thresh: 0.65\n"
    )
    return path


def sample(source):
    data = generate(source, source.parent / "first.html")
    return {**data["draft"], "candidates": {
        "HOME": {"x_m": -0.75, "y_m": -0.75, "yaw_rad": 0},
        "S1": {"x_m": 0.25, "y_m": -0.25, "yaw_rad": math.pi / 2},
    }}


def test_draft_round_trip_cannot_replace_measurements(source, tmp_path):
    draft = sample(source)
    path = tmp_path / "waypoints.yaml"
    path.write_text(json.dumps(draft))
    page = tmp_path / "second.html"
    data = generate(source, page, path)
    assert data["draft"] == draft and draft["motion_authorized"] is False
    assert data["x"] == [-0.75, -0.25, 0.25] and data["y"] == [-0.25, -0.75]
    assert page.stat().st_mode & 0o077 == 0
    with pytest.raises(ValueError, match="frame_id"):
        check(source, path)
    with pytest.raises(FileExistsError):
        generate(source, page)
    source.write_text(source.read_text() + "# updated\n")
    with pytest.raises(ValueError, match="지도"):
        generate(source, tmp_path / "third.html", path)


@pytest.mark.parametrize("override", [
    {"x_m": -0.75}, {"x_m": -0.25}, {"x_m": 0.5}, {"x_m": 0.24},
    {"x_m": -0.75, "y_m": -0.75}, {"yaw_rad": 4}, {"yaw_rad": None}, {"yaw_rad": True},
])
def test_reject_modified_pose(source, tmp_path, override):
    draft = sample(source)
    draft["candidates"]["S1"].update(override)
    path = tmp_path / "candidate.json"
    path.write_text(json.dumps(draft))
    output = tmp_path / "second.html"
    with pytest.raises(ValueError):
        generate(source, output, path)
    assert not output.exists()


def test_keep_draft_private_and_separate(source, tmp_path):
    source.write_text(source.read_text() + "extra: '</script><i>private_value</i>'\n")
    draft = sample(source)
    html = (tmp_path / "first.html").read_text()
    assert "private_value" not in html and str(tmp_path) not in html
    with pytest.raises(ValueError, match="저장소"):
        generate(source, SIM / "overwriting-source.html")
    path = tmp_path / "draft.json"
    path.write_text(json.dumps(draft).replace('"S1":', '"HOME":'))
    with pytest.raises(ValueError, match="중복"):
        generate(source, tmp_path / "second.html", path)
    draft["motion_authorized"] = True
    path.write_text(json.dumps(draft))
    with pytest.raises(ValueError, match="초안"):
        generate(source, tmp_path / "second.html", path)


@pytest.mark.parametrize("worktree", [False, True])
def test_reject_output_in_another_checkout_even_through_symlink(source, tmp_path, worktree):
    checkout = tmp_path / "other"
    nested = checkout / "new"
    nested.mkdir(parents=True)
    if worktree:
        (checkout / ".git").write_text("gitdir: /example")
    else:
        (checkout / ".git").mkdir()
    alias = tmp_path / "link"
    alias.symlink_to(nested, target_is_directory=True)
    with pytest.raises(ValueError, match="저장소"):
        generate(source, alias / "private.html")
    assert not (nested / "private.html").exists()


def test_local_browser_five_stops_and_orientation(tmp_path):
    playwright = pytest.importorskip("playwright.sync_api")
    source = SIM / "maps/board_detour.yaml"
    output = tmp_path / "preview.html"
    data = generate(source, output)
    pixels = check(source, SIM / "waypoints.yaml")["pixel_from_top_left"]
    path = tmp_path / "download.json"
    with playwright.sync_playwright() as api:
        browser = api.chromium.launch()
        page = browser.new_page(offline=True, viewport={"width": 780, "height": 360})
        errors, requests = [], []
        page.on("pageerror", lambda exc: errors.append(str(exc)))
        page.on("request", lambda req: requests.append(req.url))
        page.goto(output.as_uri())
        box = page.locator("canvas").bounding_box()

        def drag(u, v, dy):
            x = box["x"] + (u + 0.5) * box["width"] / len(data["x"])
            y = box["y"] + (v + 0.5) * box["height"] / len(data["y"])
            page.mouse.move(x, y)
            page.mouse.down()
            page.mouse.move(x, y + dy)
            page.mouse.up()

        drag(0, 0, 12)
        assert "미확인" in page.locator("#status").inner_text()
        drag(2, 2, 12)
        assert "점유" in page.locator("#status").inner_text()
        drag(*pixels["HOME"], 0)
        assert page.locator("#save").is_disabled()
        for index, (name, (u, v)) in enumerate(pixels.items()):
            page.get_by_role("button", name=name, exact=True).click()
            if index:
                drag(*pixels["HOME"], 12)
                assert "같은 셀" in page.locator("#status").inner_text()
            drag(u, v, 30 if index % 2 else -30)
        assert "1.250" in page.locator("#distance").inner_text()
        assert requests == [output.as_uri()]
        with page.expect_download() as download:
            page.locator("#save").click()
        download.value.save_as(path)
        assert '시험 범위 밖' in page.locator("#distance").inner_text()
        assert page.locator("#save").is_enabled()
        # A saved draft must be reusable without installing Python on the viewer.
        page.reload()
        page.locator("#load").set_input_files(str(path))
        page.get_by_text("5 / 5", exact=True).wait_for(timeout=2000)
        assert page.locator(".pin").count() == 5
        bad = json.loads(path.read_bytes())
        bad["source_sha256"]["image"] = "0" * 64
        other = tmp_path / "other.json"
        original = path.read_text()
        for text in (
            json.dumps(bad),
            original.replace('"HOME":', r'"H\u004fME": {}, "HOME":', 1),
            original.replace('"yaw_rad":', '"yaw_rad": 0, "yaw_rad":', 1),
            original.replace('"x_m":', '"extra": 1, "x_m":', 1),
        ):
            page.get_by_role("button", name="HOME", exact=True).click()  # clear any error
            other.write_text(text)
            page.locator("#load").set_input_files(str(other))
            page.locator("#status.error").wait_for(timeout=2000)
            assert page.locator(".pin").count() == 5
        assert not errors
        browser.close()

    result = generate(source, tmp_path / "loaded.html", path)["draft"]["candidates"]
    for index, (name, (u, v)) in enumerate(pixels.items()):
        assert result[name]["x_m"] == data["x"][u]
        assert result[name]["y_m"] == data["y"][v]
        assert result[name]["yaw_rad"] == pytest.approx((-1 if index % 2 else 1) * math.pi / 2)
