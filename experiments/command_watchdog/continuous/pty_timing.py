"""Optional PTY test timing probe. Never alters any command, deadline, or result.

From the repository root in the same environment as the PTY tests:
  PYTHONPATH="$PWD:$PYTHONPATH" python3 -m experiments.command_watchdog.continuous.pty_timing -q experiments/command_watchdog/{continuous,opencr}
Use only on a single host. Compare the same tests serially with and without a SIM load.
"""
import multiprocessing
import time
import re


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


def fault_overlaps(message, samples):
    """Overlap with the failing interval only. Shared delay does not prove causality."""
    # Prefer the last accepted read through failure over just the final SDK call.
    cycles = re.findall(r'cycle_ns=(\d+)\.\.(\d+)', message)
    for start, end in dict.fromkeys(cycles or re.findall(r'window_ns=(\d+)\.\.(\d+)', message)):
        a, b = int(start), int(end)
        if not 0 < a < b:
            continue
        overlap = sum(max(0, min(b, round(t2 * 1e9)) - max(a, round(t1 * 1e9)))
                      for t1, t2, *_ in samples)
        yield a, b, overlap


class Observe:
    def __init__(self):
        self.runs = []

    def pytest_runtest_call(self, item):
        self.start = time.monotonic()

    def pytest_runtest_logreport(self, report):
        if report.when == 'call':
            self.runs.append((report.nodeid, report.outcome, getattr(self, 'start', time.monotonic() - report.duration),
                              time.monotonic(), report.duration, report.longreprtext if report.failed else ""))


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
    for name, result, t1, t2, duration, detail in probe.runs:
        gaps = [s for s in samples if s[0] < t2 and s[1] > t1]
        longest = max([s[2] for s in gaps], default=0)
        if longest or result != 'passed':
            print(f'{result} {name} window={t1:.5f}..{t2:.5f} '
                  f'call_ms={1e3*duration:.1f} max_probed_gap_ms={1e3*longest:.1f}')
        if result == 'failed':
            for a, b, overlap in fault_overlaps(detail, gaps):
                print(f'  fault_ns={a}..{b} window_ms={(b-a)/1e6:.2f} '
                      f'probe_overlap_ms={overlap/1e6:.2f}')
            for begin, end, gap, skew in gaps:
                print(f'  {begin:.5f}..{end:.5f} period_ms={1e3*gap:.1f} skew_ms={1e3*skew:.2f}')
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
