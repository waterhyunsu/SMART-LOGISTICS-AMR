"""Offline #80 reproduction and redacted counts. Run from the repository root."""
import argparse
from hashlib import sha256
from importlib.metadata import version
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path('experiments/command_watchdog')
HERE = ROOT / 'opencr/stop_evidence'
CONT = ROOT / 'continuous'
MODULE = 'experiments.command_watchdog.opencr.stop_evidence'


def worker_cases():
    """Require the reviewed cases even when new tests are added."""
    required = {
        'test_stationary_link', 'test_planned_driver_to_worker', 'test_release_snapshot',
        'test_missing_wheel_samples', 'test_stationary_creep', 'test_virtual_out_and_back_75cm',
    }
    common = ('post near blind foreign-command foreign-goal late-nav normal gap missing '
              'cached late stale-first silence close ack-loss')
    for group, cases in {
        'virtual_leg': 'confirmed late overrun stall silence',
        'lease_release': 'expiry-28 stuck-105 early-5 reconnect-28 premature-6 bench-6 unapproved-28',
        'worker': common + ' busy interlock cancel-wait',
        'single_writer': common,
        'local_link': ('normal host_kill disconnect slow late wrong_plan seq wrong_mode '
                       'bad_echo debug lost_motor lost_lease residual foreign_idle'),
    }.items():
        required.update(f'test_{group}[{case}]' for case in cases.split())
    return required


def describe_sdk():
    if os.getenv('MOVEIT_TEST_JAZZY_SDK') == '1':
        return subprocess.getoutput("dpkg-query -W ros-jazzy-dynamixel-sdk")[:100]
    sdk = Path(os.environ['DXL_CPP'])
    pins = {
        'protocol2_packet_handler': '2f113c261634c810eb4ecbaeffe7913c87744408477b79aa7ee57fbe926fc7d3',
        'port_handler_linux': 'ad3072396fbc7ad4de27c6c747f6cf56a381e0502eb150258913a9aec6e8c534',
    }
    if all(sha256((sdk / f'src/dynamixel_sdk/{f}.cpp').read_bytes()).hexdigest() == digest
           for f, digest in pins.items()):
        return '4.1.0 / 1710dbd (Linux port + Protocol 2 source match only)'
    return 'unverified SDK source'


def distance_detail(folder, log):
    cycles = re.findall(r'cycle_fail seq=(\d+) last_checked=\d+ wake_age_us=(\d+) '
                        r'ack_age_us=(\d+) cycle_ns=(\d+)\.\.(\d+)', log)
    notes = []
    for direction in ('out75', 'back75'):
        path = folder / 'test_traced_round_trip' / (direction + '.json')
        if not path.exists():
            notes.append(f'{direction} trace unavailable')
            continue
        trace = json.loads(path.read_text())
        calls = [r for r in trace['host'] if r['op'] in ('read', 'write', 'tx_only')]
        bad = next((r for r in calls if r['op'] != 'tx_only' and (r['rc'] or r['error'])), None)
        if not bad:
            notes.append(f'{direction} SDK errors=0' if calls else f'{direction} SDK unknown')
            continue
        duration = (bad['end_ns'] - bad['start_ns']) / 1e6
        notes.append(f"{direction} {bad['op']} rc={bad['rc']} err={bad['error']} "
                     f"SDK={duration:.3f}ms ACK-at-return={bad['ack_age_ms']}ms")
        # Do not assign a late reply to the next transaction by ordinal alone.
        candidates = [p for p in trace['wire'] if p['addr'] == bad['addr']
                      and p['length'] == bad['length']
                      and bad['start_ns'] <= p['wire_ns'] <= bad['end_ns']]
        if len(candidates) == 1 and candidates[0]['board_rx_ns']:
            p = candidates[0]
            notes.append(f"rx=+{(p['board_rx_ns'] - bad['start_ns']) / 1e6:.3f}ms")
            if p['reply_ns']:
                notes.append(f"reply=+{(p['reply_ns'] - bad['start_ns']) / 1e6:.3f}ms")
            else:
                notes.append('reply unobserved')
        else:
            notes.append('in-call board match unknown')
    if cycles:
        seq, wake, age, _, _ = cycles[-1]
        notes.append(f'cycle={seq} wake={int(wake)/1000:.3f}ms '
                     f'ACK-at-fault={int(age)/1000:.3f}ms')
    return ', '.join(notes)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['short', 'long', 'all'])
    args = parser.parse_args()
    if not (HERE / 'trace.hpp').is_file() or os.getenv('ROS_DISTRO') != 'jazzy':
        parser.error('Run at repository root in a Jazzy shell')
    if not os.getenv('TB3_SOURCE') or not os.getenv('OPENCR_WAFFLE_SRC'):
        parser.error('Set TB3_SOURCE and OPENCR_WAFFLE_SRC')
    if os.getenv('MOVEIT_TEST_JAZZY_SDK') != '1' and not os.getenv('DXL_CPP'):
        parser.error('Set DXL_CPP or use MOVEIT_TEST_JAZZY_SDK=1')
    os.umask(0o077)
    out = Path(tempfile.mkdtemp(prefix='moveit-c80-review.', dir=Path.home()))
    print('Private results:', out, flush=True)
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',
               MOVEIT_TEST_GUARD_PTY='1', MOVEIT_TEST_SDK_LEG='1')
    env.pop('PYTEST_ADDOPTS', None)
    env.pop('MOVEIT_TEST_TWO_LEGS', None)
    notes = []
    checks = []

    def note(msg):
        notes.append(msg)
        print(msg, flush=True)
        (out / 'summary.md').write_text('\n'.join('- ' + line for line in notes) + '\n')

    def run(tag, cmd):
        print('Running', tag, flush=True)
        path = out / (tag + '.log')
        with path.open('w') as log:
            run_env = dict(env, C80_RESULTS=str(out / tag))
            done = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=run_env)
        return done.returncode, path.read_text(errors='replace')

    def suite(tag, count, *paths, required=None):
        xml = out / (tag + '.xml')
        rc, log = run(tag, [sys.executable, '-m', 'pytest', '-v', '-s', '-p',
                            'no:cacheprovider', f'--junitxml={xml}', *paths])
        rows = ET.parse(xml).findall('.//testcase') if xml.exists() else []
        failed = [r for r in rows if r.find('failure') is not None or r.find('error') is not None]
        skipped = sum(r.find('skipped') is not None for r in rows)
        passed = len(rows) - len(failed) - skipped
        missing = required - {r.get('name') for r in rows} if required else set()
        complete = not missing if required else len(rows) == count
        omitted = len(missing) if required else max(0, count-len(rows))
        checks.append(rc == 0 and complete and passed == len(rows))
        note(f'{tag} 통과 {passed} / 실패·오류 {len(failed)} / '
             f'미실시 {skipped + omitted} / exit {rc}')
        if missing:
            note('MISSING ' + ', '.join(sorted(missing)))
        if failed:
            note('CHECK ' + ', '.join(r.get('name', '?') for r in failed))
        if tag.startswith('distance'):
            note(distance_detail(out / tag, log))
        if tag == 'approval' and 'Failed: PRE_APPROVAL_HEARTBEAT' in log:
            note('A 확인 필요. 잔류값 없는 첫 tick에서 수동 승인 전 하트비트 관측.')

    note('MOCK #80 915213b + #69 승인 연동 / ' + platform.freedesktop_os_release()['PRETTY_NAME']
         + ' ' + platform.machine() + ' / Jazzy / Python ' + platform.python_version()
         + ' / pytest ' + version('pytest')
         + ' / g++ ' + subprocess.check_output(['g++', '-dumpfullversion'], text=True).strip()
         + ' / SDK ' + describe_sdk())
    if args.phase != 'long':
        suite('baseline', 23, HERE / 'test_loss.py', HERE / 'test_waffle.py')
        rc, log = run('mutations', [sys.executable, '-m', MODULE + '.mutants'])
        detected = re.search(r'MUTATIONS detected=(\d+)/7', log)
        checks.append(rc == 0 and detected is not None and detected[1] == '7')
        if detected:
            note(f'결함 검출 {detected[1]}/7 (기대 사유 외 결과는 CHECK)')
            for group in ('reconnect', 'delay', 'motor'):
                hits = [s for s in log.splitlines() if s.startswith(group + ' ')]
                note(f'{group} 기대 사유 {sum(not s.endswith("CHECK") for s in hits)}/{len(hits)}')
        else:
            note(f'결함 검사 집계 불가 exit {rc}')
        suite('approval', 1, HERE / 'audit_preapproval.py')
        suite('regression', 29, *sorted((ROOT / 'opencr').glob('test_*.py')),
              CONT / 'test_pty_timing.py')
        required = worker_cases()
        suite('worker', len(required), CONT / 'test_leg_worker.py', '-k', 'not two_pty_legs',
              required=required)
        exe = out / 'cycle'
        rc, _ = run('compile', ['g++', '-std=c++17', '-pthread', '-Wall', '-Wextra',
                                '-Werror', '-pedantic', '-fsanitize=undefined',
                                '-fno-sanitize-recover=all', CONT / 'driver_cycle_test.cpp',
                                '-o', exe])
        if rc:
            note('고정 시계 빌드 실패 / 실행 미실시 1')
        else:
            rc, _ = run('cycle', [exe])
            note('고정 시계 ' + ('실패 1' if rc else '통과 1'))
        checks.append(rc == 0)
    if args.phase != 'short':
        env['MOVEIT_TEST_TWO_LEGS'] = '1'
        for i in range(1, 4):
            suite(f'distance{i}', 1, HERE / 'test_distance.py')
    note('REAL 독립 차단·재연결 잠금·실물 제동 미실시 3. 위험 재현은 정지 성공에 미포함.')
    return int(not all(checks))


if __name__ == '__main__':
    raise SystemExit(main())
