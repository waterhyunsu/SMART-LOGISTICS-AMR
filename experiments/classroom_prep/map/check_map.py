"""강의실 지도와 지점 파일을 오프라인으로 검사한다. ROS 연결과 주행 승인은 없다."""
import argparse
import hashlib
import json
import math
import re
import struct
import sys
from contextlib import contextmanager
from fractions import Fraction
from io import BytesIO
from itertools import islice
from pathlib import Path

import yaml
from PIL import Image


class UniqueKeys(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        value = super().construct_mapping(node, deep=deep)
        if len(value) != len(node.value):
            raise ValueError("YAML 중복 키가 있습니다")
        return value


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("좌표와 지도 수치는 유한한 숫자여야 합니다")
    return value


def grid_index(position, origin, resolution):
    # Avoid rounding an upper boundary into the last cell, e.g. 0.30 / 0.1.
    value, offset, step = (Fraction(str(n)) for n in (position, origin, resolution))
    return (value - offset) // step


def map_geometry(meta):
    origin = meta["origin"]
    if not isinstance(origin, list) or len(origin) != 3:
        raise ValueError("지도 원점은 [x, y, yaw] 배열이어야 합니다")
    x0, y0, angle = map(number, origin)
    res = number(meta["resolution"])
    if res <= 0 or angle != 0:
        raise ValueError("양의 해상도와 회전 없는 원점만 지원합니다")
    free, occupied = map(number, (meta["free_thresh"], meta["occupied_thresh"]))
    negate = meta["negate"]
    if not (0 <= free < occupied <= 1) or type(negate) not in (int, bool) or negate not in (0, 1):
        raise ValueError("지도 임계값과 negate를 확인하세요")
    # MapMetaData sends resolution as float32. A boundary point can change cells.
    ros_res, = struct.unpack("!f", struct.pack("!f", float(res)))
    if not math.isfinite(ros_res) or ros_res <= 0:
        raise ValueError("ROS float32 해상도를 확인하세요")
    return x0, y0, res, ros_res


def cell_state(meta, pixel):
    prob = (pixel if meta["negate"] else 255 - pixel) / 255
    if prob < meta["free_thresh"]:
        return "자유"
    return "점유" if prob > meta["occupied_thresh"] else "미확인"


def check_cells(meta, img, stops, target):
    x0, y0, res, ros_res = map_geometry(meta)
    if not isinstance(stops, dict) or target == "HOME" or not {"HOME", target} <= stops.keys():
        raise ValueError(f"HOME과 별도 시험 지점 {target}이 필요합니다")

    def validate(name, u, v, owners, basis):
        if not (0 <= u < img.width and 0 <= v < img.height):
            raise ValueError(f"{basis}{name}이 지도 범위를 벗어납니다")
        detail = cell_state(meta, img.getpixel((u, v)))
        if detail != "자유":
            raise ValueError(f"{basis}{name}의 중심 셀이 {detail} 상태입니다")
        if (u, v) in owners:
            raise ValueError(f"{basis}{name}과 {owners[u, v]}이 같은 셀입니다")
        owners[u, v] = name

    pixels = {}
    owners = {}
    ros_owners = {}
    for name, pose in stops.items():
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise ValueError("지점 ID를 확인하세요")
        if not isinstance(pose, dict) or set(pose) != {"x", "y", "yaw"}:
            raise ValueError(f"{name}에는 x, y, yaw 세 값이 필요합니다")
        x, y, _ = [number(pose[key]) for key in ("x", "y", "yaw")]
        u = grid_index(x, x0, res)
        v = img.height - 1 - grid_index(y, y0, res)
        validate(name, u, v, owners, "")
        col = math.floor((float(x) - x0) / ros_res)
        row = img.height - 1 - math.floor((float(y) - y0) / ros_res)
        validate(name, col, row, ros_owners, "ROS float32 기준 ")
        pixels[name] = (u, v)
    return pixels


def validate_raster(pgm, size):
    # Pillow can silently shift a binary raster or clamp values above maxval.
    tokens = (m for m in re.finditer(rb"#[^\r\n]*|[^\s#]+", pgm) if not m[0].startswith(b"#"))
    header = list(islice(tokens, 4))
    if len(header) != 4 or not all(t[0].isdigit() for t in header[1:]):
        raise ValueError("PGM 헤더를 확인하세요")
    width, height, maximum = (int(t[0]) for t in header[1:])
    if (width, height) != size or not 0 < maximum <= 255:
        raise ValueError("PGM 크기와 최대 픽셀값을 확인하세요")
    if header[0][0] == b"P5":
        # Exactly one separator. The first sample may itself be whitespace.
        end = header[-1].end()
        pixels = memoryview(pgm)[end + 1:]
        if (not pgm[end:end+1].isspace() or len(pixels) != width * height
                or (maximum < 255 and max(pixels) > maximum)):
            raise ValueError("PGM 픽셀 수와 값을 확인하세요")
    else:
        count = 0
        for count, value in enumerate(tokens, 1):
            if not value[0].isdigit() or int(value[0]) > maximum:
                raise ValueError("PGM 픽셀값을 확인하세요")
        if count != width * height:
            raise ValueError("PGM 픽셀 수를 확인하세요")


@contextmanager
def open_map(meta_path):
    raw_map = meta_path.read_bytes()
    meta = yaml.load(raw_map, Loader=UniqueKeys)
    if not isinstance(meta, dict):
        raise ValueError("YAML 최상위는 키-값 구조여야 합니다")
    name = meta.get("image")
    if not isinstance(name, str) or Path(name).name != name or not name.lower().endswith(".pgm"):
        raise ValueError("image에는 같은 폴더의 PGM 파일명만 적으세요")
    path = meta_path.parent / name
    if path.is_symlink() or not path.is_file():
        raise ValueError("지도 YAML과 같은 디렉터리에 있는 일반 PGM 파일이 필요합니다")
    pgm = path.read_bytes()
    if meta.get("mode", "trinary") != "trinary" or not pgm.startswith((b"P5", b"P2")):
        raise ValueError("trinary PGM 지도만 지원합니다")
    with Image.open(BytesIO(pgm)) as img:
        if img.mode != "L":
            raise ValueError("8비트 회색조 지도를 사용해 주세요")
        validate_raster(pgm, img.size)
        yield meta, img, raw_map, pgm


def inspect_files(meta_path, stops_path, target="S1"):
    """Return the report and the exact inputs checked, for B's offline scenario."""
    raw_stops = stops_path.read_bytes()
    src = yaml.load(raw_stops, Loader=UniqueKeys)
    if not isinstance(src, dict):
        raise ValueError("YAML 최상위는 키-값 구조여야 합니다")
    if src.get("frame_id") != "map":
        raise ValueError("frame_id 값은 map이어야 합니다")
    with open_map(meta_path) as (meta, img, raw_map, pgm):
        pixels = check_cells(meta, img, src["waypoints"], target)
    hashes = {
        key: hashlib.sha256(raw).hexdigest()
        for key, raw in (("map_yaml", raw_map), ("image", pgm), ("waypoints_yaml", raw_stops))
    }
    report = {
        "file_check": "OK",
        "motion_authorized": False,
        "sha256": hashes,
        "pixel_from_top_left": pixels,
        "note": "중심 셀만 검사했습니다. 경로·차체 여유·위치 추정·현장 정지 여부는 미확인입니다.",
    }
    return report, src["waypoints"], raw_map, meta["image"], pgm


def check(meta_path, stops_path, target="S1"):
    return inspect_files(meta_path, stops_path, target)[0]


INPUT_ERRORS = (
    ValueError, OSError, TypeError, KeyError, OverflowError, SyntaxError,
    Image.DecompressionBombError, yaml.YAMLError,
)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("waypoints_yaml", type=Path)
    parser.add_argument("--target", default="S1")
    args = parser.parse_args()
    try:
        report = check(args.map_yaml, args.waypoints_yaml, args.target)
    except INPUT_ERRORS as exc:
        print(f"파일 검사 보류 · {exc}", file=sys.stderr)
        sys.exit(1)
    print(json.dumps(report, ensure_ascii=False, indent=2))
