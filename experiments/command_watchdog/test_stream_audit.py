"""The field observer only sees timestamps and near counts. No ROS or hardware."""
import json
from pathlib import Path
import subprocess

import pytest


@pytest.fixture(scope='module')
def audit(tmp_path_factory):
    binary = tmp_path_factory.mktemp('window') / 'audit'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    Path(__file__).with_name('stream_audit.cpp'), '-o', binary], check=True)
    def run(*lines):
        result = subprocess.run([binary], text=True, capture_output=True,
                                input='\n'.join(lines)+'\n', timeout=3)
        summary = json.loads(result.stdout) if result.stdout else {}
        if summary:
            assert summary['motion_authorized'] is False
        return result.returncode, summary
    return run


SCAN = 'S 1 100 100 0'
PAIR = 'P 2 101 101 101 101'
END = 'E 3 102'


def test_stream_closed(audit):
    assert audit(SCAN, PAIR, END)[0] == 0
    for lines in [(SCAN, END), (PAIR, END), (SCAN, PAIR), (SCAN, PAIR, END, SCAN),
                  (SCAN + ' extra', PAIR, END), (SCAN, PAIR, 'E 3 101')]:
        assert audit(*lines) == (2, {})


def test_evidence_retained(audit):
    rc, out = audit('S 1 100 100 2', PAIR, 'S 3 102 102 0', 'E 4 103')
    assert rc == 1 and out['near_frames'] == 1 and out['timing_fault_rows'] == 0
    assert audit(SCAN, 'P 2 101 101 100 101', END)[1]['mismatched'] == 1


def test_late_data_cannot_heal_expiry(audit):
    assert audit(SCAN, PAIR, 'E 180000001 180000100')[0] == 0
    assert audit(SCAN, PAIR, 'E 180000002 180000101')[0] == 1
    assert audit('S 1 100 101 0', PAIR, END)[0] == 1
    assert audit(SCAN, PAIR, 'S 3 102 100 0', 'E 4 103')[0] == 1
    pairs = [f'P {i} {i} {i} {i} {i}' for i in (100000000, 200000000, 300000000, 400000000)]
    assert audit('S 1 1 1 0', *pairs, 'S 500000001 500000001 500000001 0',
                 'E 500000002 500000002')[0] == 1
