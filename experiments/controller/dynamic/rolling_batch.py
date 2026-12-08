"""Run in an empty dedicated SIM output directory. Never overwrite completed data."""

import argparse
import itertools
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ARMS = ("MPPI", "RPP", "FOT")


def schedule(first, count, scenes):
    orders = list(itertools.permutations(ARMS))
    for i in range(count):
        for scene in scenes if i % 2 == 0 else scenes[::-1]:
            for arm in orders[(i + (scene == 2) * 3) % 6]:
                yield scene, first + i, arm


def reap(partition):
    # ros2 launch can exit before Gazebo. Only reap our own orphaned server.
    for p in Path("/proc").glob("[0-9]*"):
        try:
            if (
                not (p / "cmdline")
                .read_bytes()
                .startswith(b"gz sim -r -s /tmp/moveit-airport-")
            ):
                continue
            if b"GZ_PARTITION=" + partition.encode() not in (
                p / "environ"
            ).read_bytes().split(b"\0"):
                continue
            if (p / "stat").read_text().split()[3] != "1":
                raise RuntimeError("Gazebo launch group still active")
            with os.fdopen(os.pidfd_open(int(p.name)), "rb", buffering=0) as fd:
                signal.pidfd_send_signal(fd.fileno(), signal.SIGTERM)
                time.sleep(1)
                if p.exists():
                    signal.pidfd_send_signal(fd.fileno(), signal.SIGKILL)
            print("reaped", partition, flush=True)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            pass


def batch(first, count, scenes):
    if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise RuntimeError("isolated SIM only")
    sha = subprocess.check_output(
        ["git", "-C", str(HERE), "rev-parse", "HEAD"], text=True
    ).strip()
    for i, (s, k, a) in enumerate(schedule(first, count, scenes)):
        tag = f"S{s}-{a}-{k}"
        result = Path(tag + ".json")
        if result.exists():
            if json.loads(result.read_text())["sha"] != sha:
                raise RuntimeError("different revision in output directory")
            continue
        log = Path(tag + ".log")
        if log.exists():
            raise RuntimeError(f"Inspect incomplete run {tag} before resuming")
        part = f"r3_exp_{tag}_{os.getpid()}"
        env = dict(os.environ, GZ_PARTITION=part, ROS_DOMAIN_ID=str(50 + i % 40))
        print(time.strftime("%T"), tag, flush=True)
        proc = subprocess.run(
            [sys.executable, "-u", str(HERE / "rolling_sim.py"), a, str(k), str(s)],
            env=env,
            start_new_session=True,
        )
        reap(part)
        proc.check_returncode()
        if not result.exists():
            raise RuntimeError("no observation file")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("first", type=int)
    ap.add_argument("count", type=int)
    ap.add_argument("scenes", type=int, nargs="+", choices=[2, 8])
    args = ap.parse_args()
    batch(args.first, args.count, args.scenes)
