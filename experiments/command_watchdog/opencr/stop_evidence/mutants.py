"""Run only the seven review counterexamples on disposable copies."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from experiments.command_watchdog.stage_driver import replace

HERE = Path(__file__).resolve().parent


def main():
    root = Path(os.environ['C80_RESULTS']).resolve()
    root.mkdir(mode=0o700, parents=True, exist_ok=False)
    good = 0
    with tempfile.TemporaryDirectory(prefix='c80-mutants-') as work:
        for kind, marker, cases in [
            ('reconnect', 'RECONNECT_NO_RESPONSE', ['serial', 'kill']),
            ('delay', 'HOST_STOP_BEFORE_READ', ['serial']),
            ('motor', 'NO_FRESH_ZERO_AT_540', []),
        ]:
            src = Path(work) / kind
            src.mkdir()
            dest = root / kind
            dest.mkdir()
            if cases:
                test = src / 'test_loss.py'
                shutil.copyfile(HERE / test.name, test)
                if kind == 'reconnect':
                    replace(test, "board.mode = 'restore'", "board.mode = 'no_reply'")
                else:
                    replace(test, 'assert tick(11) is None', 'time.sleep(.250)\n                assert tick(11) is None')
                names = [f'test_loss_after_motion[{model}-{loss}]'
                         for model in ('hold', 'heartbeat') for loss in cases]
            else:
                test = src / 'test_waffle.py'
                shutil.copyfile(HERE / test.name, test)
                probe = src / 'waffle_probe.cpp'
                shutil.copyfile(HERE / probe.name, probe)
                replace(probe, 'step(540);', 'now = 540; update_connection_state_with_ros2_node();')
                names = ['test_upstream_decisions[late_reconnect]']
            xml = dest / 'mutant.xml'
            cmd = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider',
                   f'--junitxml={xml}', *(f'{test}::{name}' for name in names)]
            with (dest / 'private.log').open('w') as log:
                run = subprocess.run(cmd, env=dict(os.environ, C80_RESULTS=str(dest)),
                                     stdout=log, stderr=subprocess.STDOUT)
            rows = ET.parse(xml).findall('.//testcase') if xml.exists() else []
            valid = (run.returncode == 1 and len(rows) == len(names)
                     and all(row.find('error') is None and row.find('skipped') is None
                             for row in rows)
                     and sorted(r.get('name') for r in rows) == sorted(names))
            for name in names:
                hit = valid and any(
                    row.get('name') == name and
                    any(f.get('message') == f'Failed: {marker}' for f in row.findall('failure'))
                    for row in rows)
                print(kind, name, marker if hit else 'CHECK')
                good += int(hit)
    print(f'MUTATIONS detected={good}/7')
    return int(good != 7)


if __name__ == '__main__':
    raise SystemExit(main())
