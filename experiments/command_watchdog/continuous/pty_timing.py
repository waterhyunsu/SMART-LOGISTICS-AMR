"""Optional PTY test timing probe. Never alters any command, deadline, or result.

From the repository root in the same environment as the PTY tests:
  PYTHONPATH="$PWD:$PYTHONPATH" python3 -m experiments.command_watchdog.continuous.pty_timing -q experiments/command_watchdog/{continuous,opencr}
Use only on a single host. Compare the same tests serially with and without a SIM load.
"""
import multiprocessing
import time


def watch(ready, done, output):
    ready.set()
    samples = []
    prev = time.monotonic()
    wall = time.time()
    while not done.is_set():
        time.sleep(.005)
        now = time.monotonic()
        real = time.time()
        elapsed = now - prev
        skew = real - wall - elapsed
        if elapsed > .015 or abs(skew) > .002:
            samples.append((prev, now, elapsed, skew))
        prev, wall = now, real
    output.send(samples)


class Observe:
    def __init__(self):
        self.runs = []

    def pytest_runtest_call(self, item):
        self.start = time.monotonic()

    def pytest_runtest_logreport(self, report):
        if report.when == 'call':
            self.runs.append((report.nodeid, report.outcome, getattr(self, 'start', time.monotonic() - report.duration),
                              time.monotonic(), report.duration))


def main():
    import sys
    import pytest
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    ctx = multiprocessing.get_context('spawn')
    ready, done = ctx.Event(), ctx.Event()
    reader, sender = ctx.Pipe(duplex=False)
    watcher = ctx.Process(target=watch, args=(ready, done, sender))
    watcher.start()
    sender.close()
    probe = Observe()
    try:
        if not ready.wait(timeout=8):
            raise RuntimeError('Clock observer unavailable')
        rc = pytest.main(sys.argv[1:], plugins=[probe])
    finally:
        done.set()
        samples = reader.recv()
        watcher.join()
    if watcher.exitcode != 0:
        raise RuntimeError('Clock observer failed')
    for name, result, t1, t2, duration in probe.runs:
        gaps = [s for s in samples if s[0] < t2 and s[1] > t1]
        longest = max([s[2] for s in gaps], default=0)
        if longest or result != 'passed':
            print(f'{result} {name} window={t1:.5f}..{t2:.5f} '
                  f'call_ms={1e3*duration:.1f} max_probed_gap_ms={1e3*longest:.1f}')
        if result == 'failed':
            for begin, end, gap, skew in gaps:
                print(f'  {begin:.5f}..{end:.5f} period_ms={1e3*gap:.1f} skew_ms={1e3*skew:.2f}')
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
