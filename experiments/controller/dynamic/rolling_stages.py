"""Resume complete trials; stop on infrastructure faults, never reroll failures."""
from pathlib import Path

from rolling_batch import batch
from rolling_report import analyze, audit, report

if __name__ == "__main__":
    batch(401, 12, [8, 2])
    scenes = [8, 2]
    for first in (413, 425):
        rows = [
            audit(p)
            for p in sorted(Path(".").glob("S?-*.json"))
            if int(p.stem.split("-")[-1]) < first
        ]
        looks = [analyze(rows, s, first - 401) for s in scenes]
        print(looks, flush=True)
        scenes = [row["scene"] for row in looks if row["decision"] == "continue"]
        if not scenes:
            break
        batch(first, 12, scenes)
    report()
