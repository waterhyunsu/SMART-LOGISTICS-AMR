"""A가 B의 HOME ↔ S1 입력과 D의 검사 결과를 원본에 대조한다. 주행 승인은 없다."""
import argparse
import hashlib
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory

from . import check_map, prepare_pair


def map_revision(hashes):
    """Hash the three fixed-size binary digests in map, image, waypoints order."""
    fields = ("map_yaml", "image", "waypoints_yaml")
    if not isinstance(hashes, dict) or set(hashes) != set(fields):
        raise ValueError("지도 YAML, PGM, 지점 YAML의 SHA-256 세 값이 필요합니다")
    digest = hashlib.sha256()
    for key in fields:
        value = hashes[key]
        if not isinstance(value, str) or not re.fullmatch("[0-9a-f]{64}", value):
            raise ValueError(f"{key}의 SHA-256을 확인하세요")
        digest.update(bytes.fromhex(value))
    return digest.hexdigest()


def _unique(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("검사 결과에 JSON 중복 키가 있습니다")
    return data


def _compare_json(path, expected):
    data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique)
    # Python equality alone would allow 0 for false and 1 for true.
    if json.dumps(data, sort_keys=True) != json.dumps(expected, sort_keys=True):
        raise ValueError(f"{path.name} 검사 결과가 원본과 일치하지 않습니다")


def reconcile(pair, d_report, *, files=None):
    """Validate a B prepare_pair directory and D check_map JSON against current sources."""
    sim = files is None
    if sim:
        files = (prepare_pair.SIM / "maps/board_detour.yaml", prepare_pair.SIM / "waypoints.yaml")
    original = check_map.check(*files)
    _compare_json(d_report, original)

    # Recreate B's empty template in private storage. Never load paths specified
    # in an unverified scenario or write to the supplied handoff directory.
    with TemporaryDirectory() as scratch:
        expected = Path(scratch) / "pair"
        report = json.loads(prepare_pair.prepare(*files, expected, sim_example=sim))
        if report["sha256"] != original["sha256"]:
            raise ValueError("검사 도중 지도 또는 지점 파일이 변경됐습니다")
        _compare_json(pair / "check.json", report)
        for reference in expected.iterdir():
            if reference.name == "check.json":
                continue
            path = pair / reference.name
            if path.is_symlink() or not path.is_file() or path.read_bytes() != reference.read_bytes():
                raise ValueError(f"{path.name} 파일이 B의 양식 또는 지도 원본과 일치하지 않습니다")

        scenario = prepare_pair.bench.load_scenarios(expected / "scenario.yaml")
        directions = [run.direction for run in scenario.runs]
        if directions != ["fwd", "rev"] or report["use_astar"] is not False:
            raise ValueError("HOME ↔ S1 양방향 Dijkstra 입력을 확인하세요")

    return {**report, "map_revision": map_revision(original["sha256"]), "directions": directions}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--sim-example", action="store_true", help="② 우회 지도와 모의 지점")
    source.add_argument("--files", nargs=2, type=Path, metavar=("MAP_YAML", "WAYPOINTS_YAML"))
    parser.add_argument("pair", type=Path, help="B의 prepare_pair 출력 폴더")
    parser.add_argument("d_report", type=Path, help="D의 check_map 출력 JSON")
    args = parser.parse_args(argv)
    try:
        report = reconcile(args.pair, args.d_report, files=args.files)
    except check_map.INPUT_ERRORS as exc:
        parser.exit(1, f"지도 대조 보류 · {exc}\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
