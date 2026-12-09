"""Cross-check the published airport trip against independent evidence."""
import csv
import json
from pathlib import Path
from zipfile import ZipFile

import pytest

from report_runs import audit

ARCHIVE = Path(__file__).parent / "results" / "measurement_inputs.zip"


@pytest.fixture
def files(tmp_path):
    names = ["optimized.json", "optimized.trajectory.csv", "cost_snapshot.json", "opt.d.log"]
    with ZipFile(ARCHIVE) as archive:
        for name in names:
            (tmp_path / name).write_bytes(archive.read(name))
    return [tmp_path / name for name in names]


def test_saved_route_reconciles(files):
    assert audit(*files)["visited"][-1] == "HOME"


@pytest.mark.parametrize("mismatch", ["shifted_trace", "wrong_destination", "arrival_error",
                                      "injection_location", "injection_displacement", "swapped_sends", "sample_gap"])
def test_inconsistent_trip_records_fail(files, mismatch):
    summary, trace, _, log = files
    doc = json.loads(summary.read_text())
    if mismatch == "shifted_trace":
        # Translating the whole trip preserves each segment length.
        with trace.open() as source:
            rows = list(csv.DictReader(source))
        with trace.open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=rows[0])
            writer.writeheader()
            for row in rows:
                writer.writerow({**row, "x_m": float(row["x_m"]) + 1.0})
    elif mismatch == "wrong_destination":
        log.write_text(log.read_text().replace("→ waypoint S3 ", "→ waypoint G8 ", 1))
    elif mismatch == "swapped_sends":
        lines = log.read_text().splitlines()
        first, second = [i for i, line in enumerate(lines) if "[SEND]" in line][:2]
        lines[first], lines[second] = lines[second], lines[first]
        log.write_text("\n".join(lines))
    elif mismatch == "sample_gap":
        doc["max_sample_gap_s"] = 0.0
    elif mismatch == "arrival_error":
        doc["goals"][-1]["world_error_m"] = 0.0
    elif mismatch == "injection_location":
        doc["injection"]["at_xy"][0] += 1.0
    elif mismatch == "injection_displacement":
        doc["injection"]["displacement_m"] += 1.0
    summary.write_text(json.dumps(doc))
    with pytest.raises(ValueError):
        audit(*files)
