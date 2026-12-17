"""Exercise the offline checklist CLI using only synthetic observations."""
import csv
import json
from pathlib import Path
import subprocess
import sys

import pytest


HERE = Path(__file__).parent


@pytest.fixture
def rows():
    with (HERE / "stationary.csv").open(encoding="utf-8-sig", newline="") as source:
        data = list(csv.reader(source))
    for row in data[1:]:
        row[4:] = ["정상", "표본, 1\n2", "비공개 기록", ""]
    return data


def run_check(tmp_path, rows, exit_code):
    path = tmp_path / "check.csv"
    with path.open("w", encoding="utf-8-sig", newline="") as target:
        csv.writer(target).writerows(rows)
    before = path.read_bytes()
    result = subprocess.run(
        [sys.executable, HERE / "stationary_review.py", path], text=True, capture_output=True,
    )
    assert result.returncode == exit_code, result.stderr
    assert path.read_bytes() == before
    assert "비공개" not in result.stdout + result.stderr
    report = json.loads(result.stdout)
    assert report["motion_authorized"] is False
    return report


def test_all_reported_normal_still_needs_on_site_approval(tmp_path, rows):
    report = run_check(tmp_path, rows, 0)
    assert report["pre_brake"]["counts"] == {"정상": 12}
    assert report["brake"]["counts"] == {"정상": 1}
    assert not report["pre_brake"]["review"]


def test_keeps_brake_separate_even_when_first(tmp_path, rows):
    brake = rows.pop()
    brake[4:] = ["미실시", "", "", ""]
    rows.insert(1, brake)
    report = run_check(tmp_path, rows, 1)
    assert not report["pre_brake"]["review"]
    assert report["brake"]["counts"] == {"미실시": 1}
    assert "제동" in report["brake"]["review"][0]["item"]


def test_missing_is_distinct_from_unknown_and_failed(tmp_path, rows):
    rows[3][4] = "미확인"
    rows[5][4] = "FAIL"
    rows.pop(9)  # one of three TF entries
    rows.pop()  # brake
    report = run_check(tmp_path, rows, 1)
    pre = report["pre_brake"]
    assert pre["counts"] == {"정상": 9, "미확인": 1, "FAIL": 1, "누락": 1}
    assert pre["review_count"] == 3
    issues = {entry["status"]: entry["item"] for entry in pre["review"]}
    assert "기체" in issues["미확인"] and "공용 PC" in issues["FAIL"]
    assert "odom에서 차체" in issues["누락"]
    assert report["brake"]["counts"] == {"누락": 1}


def test_does_not_promote_incomplete_or_contradictory_normal_rows(tmp_path, rows):
    rows[1][5] = " "
    rows[4][6] = ""
    rows[8][6] = "다른 항목 미확인"
    rows[8][7] = "/tf_static 무출력, 재확인 예정"
    report = run_check(tmp_path, rows, 1)
    pre = report["pre_brake"]
    assert pre["counts"] == {"정상": 12}
    assert pre["review_count"] == 3
    assert all(issue["reasons"] for issue in pre["review"])
    assert "tf_static" in pre["review"][2]["item"]
    assert "무출력" in " ".join(pre["review"][2]["reasons"])


def test_unknown_without_reason_or_next_step_flags_both(tmp_path, rows):
    rows[1][4:] = ["미확인", "", "", ""]
    report = run_check(tmp_path, rows, 1)
    reasons = " ".join(report["pre_brake"]["review"][0]["reasons"])
    assert "사유" in reasons and "조치" in reasons


@pytest.mark.parametrize("invalid", ["header", "unknown", "duplicate", "short", "long", "nul", "verdict"])
def test_malformed_checklist_has_no_partial_report(tmp_path, rows, invalid):
    if invalid == "header":
        rows[0][1] = rows[0][2]
    elif invalid == "unknown":
        rows[1][0] = "비공개"
    elif invalid == "duplicate":
        rows.append(rows[1])
    elif invalid == "short":
        rows[2].pop()
    elif invalid == "long":
        rows[2].append("비공개")
    elif invalid == "nul":
        rows[2][5] = "\x00"
    else:
        rows[1][4] = "비공개"
    report = run_check(tmp_path, rows, 2)
    assert report["error"] and "pre_brake" not in report
