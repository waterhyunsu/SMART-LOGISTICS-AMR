"""C·D 정지 점검표의 원판정과 재검토 항목을 집계한다. 현장 승인은 별도다."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import re


TEMPLATE = Path(__file__).with_name("stationary.csv")
NORMAL = {"정상", "PASS"}
STATUSES = NORMAL | {"미확인", "미실시", "실패", "이상", "UNKNOWN", "FAIL"}
UNRESOLVED = re.compile(r"미확인|미실시|미기록|무출력|미수신|불일치|실패|\b(?:unknown|fail)\b", re.I)


def read_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.reader(source, strict=True)
        header = next(reader, [])
        rows = {}
        for row in reader:
            if len(row) != 8 or any("\x00" in value for value in row):
                raise ValueError(f"{reader.line_num}행의 열 수 또는 문자를 확인하세요.")
            key = tuple(field.strip() for field in row[:4])
            if key in rows:
                raise ValueError(f"{reader.line_num}행에 중복 항목이 있습니다.")
            rows[key] = (reader.line_num, *(field.strip() for field in row[4:]))
    return header, rows


def review_reasons(status, observation, evidence, action):
    if status not in NORMAL:
        reasons = [status]
        if status not in {"미실시", "누락"}:
            if not evidence:
                reasons.append("근거 또는 사유 누락")
            if not action:
                reasons.append("다음 조치 누락")
        return reasons
    reasons = []
    if not observation:
        reasons.append("관측값 누락")
    if not evidence:
        reasons.append("근거 누락")
    markers = UNRESOLVED.findall(" ".join((observation, evidence, action)))
    for marker in dict.fromkeys(markers):
        reasons.append(f"정상 판정과 ‘{marker}’ 표현 대조 필요")
    return reasons


def summarize(keys, rows):
    counts = Counter()
    issues = []
    for key in keys:
        line, status, *notes = rows.get(key, (None, "누락", "", "", ""))
        counts[status] += 1
        reasons = review_reasons(status, *notes)
        if reasons:
            issues.append({"item": " / ".join(key), "line": line,
                           "status": status, "reasons": reasons})
    return {"counts": counts, "review_count": len(issues), "review": issues}


def review(path):
    header, expected = read_rows(TEMPLATE)
    brake = [key for key in expected if key[:3] == ("A·C·D", "현장", "후속 단계")]
    if len(expected) != 13 or len(brake) != 1 or len(header) != 8:
        raise ValueError("기준 점검표를 확인하세요.")
    submitted, rows = read_rows(path)
    if submitted != header:
        raise ValueError("점검표 머리글이 양식과 다릅니다.")
    for key, (line, status, *_) in rows.items():
        if key not in expected or status not in STATUSES:
            raise ValueError(f"{line}행의 점검 항목 또는 판정을 확인하세요.")
    return {
        "motion_authorized": False,
        "note": "파일 검토 전용입니다. Gate 0 현장 확인과 별도 승인이 필요합니다.",
        "pre_brake": summarize([key for key in expected if key not in brake], rows),
        "brake": summarize(brake, rows),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    args = parser.parse_args()
    try:
        report = review(args.csv)
    except (OSError, csv.Error, UnicodeError):
        report = {"motion_authorized": False, "error": "UTF-8 CSV 파일 읽기에 실패했습니다."}
    except ValueError as exc:
        report = {"motion_authorized": False, "error": str(exc)}
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if "error" in report:
        return 2
    return int(bool(report["pre_brake"]["review"] or report["brake"]["review"]))


if __name__ == "__main__":
    raise SystemExit(main())
