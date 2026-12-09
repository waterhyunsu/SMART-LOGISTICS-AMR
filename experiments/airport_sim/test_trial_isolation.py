"""Managed trials reserve both ROS discovery and Gazebo transport before launching."""
import os
import subprocess
import sys
import time
from uuid import uuid4


import run_case


def test_concurrent_trials_cannot_share_a_domain_or_partition(tmp_path, monkeypatch):
    fake = tmp_path / "ros2"
    fake.write_text(f"#!{sys.executable}\nimport signal\nsignal.pause()\n")
    fake.chmod(0o755)
    for name in ("sim_environment.py", "run_case.py"):
        (tmp_path / name).write_bytes((run_case.HERE / name).read_bytes())
    verifier = tmp_path / "verify_airport.py"
    verifier.write_text("import signal\nfrom pathlib import Path\n"
                        "Path(__file__).with_name('in-init').touch()\nsignal.pause()\n")
    key = f"test_{uuid4().hex}"
    # The children use inert executables, but acquire real host-wide trial locks.
    # Find free SIM domains so a running airport trial can keep its reservation.
    domains = []
    with monkeypatch.context() as probe:
        probe.setenv("GZ_PARTITION", key)
        for candidate in range(97, 4, -1):
            probe.setenv("ROS_DOMAIN_ID", str(candidate))
            try:
                with run_case.reserve_trial():
                    domains.append(str(candidate))
            except ValueError as error:
                if "using ROS_DOMAIN_ID=" not in str(error):
                    raise
            if len(domains) == 2:
                break
    first_domain, other_domain = domains
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", ROS_DOMAIN_ID=first_domain.zfill(3),
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_STATIC_PEERS="", GZ_PARTITION=key)
    cmd = [sys.executable, str(tmp_path / "run_case.py"), "fifo"]
    first = subprocess.Popen([*cmd, str(tmp_path/"first")], env=env)
    try:
        deadline = time.monotonic() + 5
        while not (tmp_path/"in-init").exists():
            assert first.poll() is None and time.monotonic() < deadline
            time.sleep(0.02)
        for domain, partition, reason in [(first_domain, key+"_other", "ROS_DOMAIN_ID"),
                                          (other_domain, key, "GZ_PARTITION")]:
            second_root = tmp_path / reason
            other = subprocess.Popen([*cmd, str(second_root)], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     text=True, env=dict(env, ROS_DOMAIN_ID=domain, GZ_PARTITION=partition))
            try:
                _, err = other.communicate(timeout=2)
                assert other.returncode == 2 and reason in err
                assert not second_root.exists() and first.poll() is None
            finally:
                if other.poll() is None:
                    other.terminate()
                    other.wait(timeout=6)
    finally:
        first.terminate()
        first.wait(timeout=6)
    # Ordinary errors after acquisition must also release both reservations.
    verifier.write_text("raise SystemExit(6)\n")
    for n in range(2):
        next_root = tmp_path / f"after-{n}"
        result = subprocess.run([*cmd, str(next_root)], env=env, capture_output=True, timeout=6)
        assert result.returncode != 0 and (next_root/"fifo.init.log").exists()
