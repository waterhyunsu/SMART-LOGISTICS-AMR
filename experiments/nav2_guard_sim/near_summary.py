"""Summarize completed public --near-trip JSON outputs. Never read launch logs."""
import argparse
import json
import math
from pathlib import Path


def _metric(data, key):
    value = data[key]
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError
    return value


def _row(index, name, leg):
    states = leg['follow_path_states']
    distance = _metric(leg, 'goal_error_m')
    yaw = _metric(leg, 'yaw_error_rad')
    duration = _metric(leg, 'sim_motion_s')
    writes = leg['writes']
    if (leg['mode'] != 'SIM' or leg['status'] != 4 or leg['stop'] not in ('zero', 'result')
            or type(states) is not list or 4 not in states or not set(states) <= {4, 5, 6}
            or distance > .08 or yaw > .10 or duration <= 1.
            or type(writes) is not int or writes < 2):
        raise ValueError
    gap = _metric(leg['timing'], 'max_update_gap_ms')
    clock = _metric(leg['timing'], 'max_clock_gap_ms')
    return (f'| {index} | {name} | {distance*100:.2f} | {yaw:.4f} | {gap:.3f} | '
            f'{clock:.3f} | {(writes-1)/duration:.2f} |')


def table(paths):
    """Reject the batch on any incomplete run. Never interpolate missing data."""
    lines = ['| 회차 | 목표 | 위치 오차 (cm) | 방향 오차 (rad) | 최대 명령 간격 (ms) | '
             '최대 시각 공백 (ms) | 출력 빈도 (Hz) |', '|---:|---|---:|---:|---:|---:|---:|']
    seen = set()
    for index, path in enumerate(paths, 1):
        try:
            file = Path(path)
            stat = file.stat()
            identity = stat.st_dev, stat.st_ino
            data = json.loads(file.read_text(encoding='utf-8'))
            rejected = data['shutdown_nonzero_rejected']
            if (identity in seen or data['mode'] != 'SIM'
                    or type(rejected) is not int or rejected < 0):
                raise ValueError
            seen.add(identity)
            for name in ('F75', 'HOME'):
                lines.append(_row(index, name, data[name]))
        except (OSError, ValueError, KeyError, TypeError, OverflowError):
            raise ValueError(f'{index}회 결과를 확인하세요. 정상 종료한 서로 다른 공개 왕복 기록이 필요합니다.') from None
    if not seen:
        raise ValueError('왕복 기록이 없습니다.')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description='공개 F75 왕복 결과를 입력 순서대로 표로 출력합니다.')
    parser.add_argument('files', nargs='+', metavar='RESULT')
    args = parser.parse_args(argv)
    try:
        print(table(args.files))
    except ValueError as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
