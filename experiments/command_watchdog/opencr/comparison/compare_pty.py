"""Offline C comparison for two pinned PR heads. Only allocate Linux pseudo-terminals."""
import argparse
import csv
import os
import re
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REFS = {"68": "0848892fe1fe72375dba8cd1505d834ad6d1dd0e",
        "72": "e0d391ebf686247ee7086b9a2b342416b4c2bc4e"}
WD = "experiments/command_watchdog"
MODES = ("normal missing left right tight_left tight_right coast expiry silence "
         "lost_write lost_read lost_stop term link_cut kill_reconnect").split()


def build():
    from experiments.command_watchdog.opencr import test_pty
    class Temp:
        def mktemp(self, name):
            folder = Path.cwd() / name
            folder.mkdir()
            return folder
    test_pty.trial.__wrapped__(Temp())


def run(binary, name):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    mode = "normal" if name in ("link_cut", "kill_reconnect") else name
    with MockOpenCR() as b:
        assert b.port.startswith("/dev/pts/")
        args = [binary, str(b._slave)]
        opts = dict(pass_fds=(b._slave,), capture_output=True, text=True)
        rc2 = ""
        resume = ""
        hb = ""
        dropped = []
        with subprocess.Popen([*args, mode], pass_fds=(b._slave,), stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True) as p:
            try:
                deadline = time.monotonic() + 4
                while (name != "missing" and not any(v or w for _, v, w in b.commands)
                       and p.poll() is None and time.monotonic() < deadline):
                    time.sleep(.002)
                if any(v or w for _, v, w in b.commands) and p.poll() is None:
                    if name == "kill_reconnect":
                        p.kill()
                    elif name == "term":
                        p.send_signal(signal.SIGTERM)
                    elif name == "link_cut":
                        # No return traffic and no delivery to board memory.
                        def cut(instruction, params):
                            if instruction == 3 and params[:2] == b'\x96\0':
                                dropped.append(struct.unpack("<i16xi", params[2:]))
                            return None
                        b._handle = cut
                    elif name == "lost_read":
                        b.delay_read = .25
                    elif name == "lost_write":
                        b.drop_writes = True
                    elif name == "lost_stop":
                        b.drop_next_stop_ack = True
                    elif name == "coast":
                        b.hold_wheels = True
                    elif name in ("left", "right", "tight_left", "tight_right"):
                        update = b._update_wheels
                        def stall(now):
                            left, right = b._velocity
                            if name.startswith("tight") and (left or right):
                                w = .07 if name.endswith("left") else -.07
                                b._velocity = tuple(round((.01 + s*.1435*w) /
                                                          (.229*.0034557519189487725))
                                                    for s in (-1, 1))
                            elif not name.startswith("tight"):
                                b._velocity = (0, right) if name == "left" else (left, 0)
                            update(now)
                        b._update_wheels = stall
                out, err = p.communicate(timeout=6)
            finally:
                if p.poll() is None:
                    p.kill()
                    p.wait()
        time.sleep(.05)
        if name in ("kill_reconnect", "link_cut"):
            count = len(b.heartbeats)
            time.sleep(.25)
            hb = len(b.heartbeats) - count
        commands = list(b.commands)
        wheels = list(b.wheels)
        if name == "kill_reconnect":
            # As in upstream, simulate independent standstill only AFTER measuring residue.
            b._velocity = (0, 0)
            result = subprocess.run([*args, "reconnect"], **opts, timeout=5)
            time.sleep(.04)
            rc2 = result.returncode
            new = b.commands[len(commands):]
            resume = sum(bool(v or w) for _, v, w in new)
            reconnect_ok = bool(new) and rc2 == 0 and result.stdout.strip() == "fault" and resume == 0
        moving = [(t,v,w) for t,v,w in commands if v or w]
        repeats = sum(not any(a[0] < t < z[0] for t,_,_ in wheels)
                      for a,z in zip(moving, moving[1:]))
        last = commands[-1][1:] if commands else None
        start = moving[0][0] if moving else 0
        stop = next((t for t,v,w in commands if start and t > start and not (v or w)), 0)
        delta = round(1000*(stop-start), 3) if stop else ""
        stable = bool(stop and moving[-1][0] < stop and last == (0,0))
        pattern = (1,7) if name == "tight_left" else (1,-7) if name == "tight_right" else (2,3)
        expected = bool(moving) and all((v,w) == pattern for _,v,w in moving)
        text = out.strip()
        reason = re.search(r"(?:guard reason |COAST final=\S+ reason=)(\d+)", err)
        why = reason.group(1) if reason else ""
        status = p.returncode == 0 and stable and expected
        if name == "normal":
            status = (status and text == "confirmed" and delta > 1000 and len(moving) == 33
                      and sum(t > stop and not (l or r) for t,l,r in wheels) >= 4)
        elif name == "missing":
            status = (p.returncode == 0 and text == "missing locked" and
                      last == (0,0) and not moving and len(wheels) == 10)
        elif name in ("left", "right", "tight_left", "tight_right"):
            side = int(name.endswith("right"))
            status = (status and text == "fault" and 470 <= delta < 700 and
                      any(x[side] == 0 and x[1-side] > 0 for t,*x in wheels if start < t < stop))
        elif name == "coast":
            status = (status and "COAST final=pending reason=13" in err and not text
                      and len(wheels) == 35 and all(l and r for t,l,r in wheels[15:]))
        elif name == "term":
            status = status and text == "closing"
        elif name == "kill_reconnect":
            status = (p.returncode == -signal.SIGKILL and last == pattern and expected
                      and bool(count) and hb == 0 and reconnect_ok)
        elif name == "link_cut":
            status = (p.returncode == 0 and expected and text == "fault" and last == pattern
                      and (0,0) in dropped and hb == 0)
        elif name.startswith("lost"):
            status = status and text == "fault" and b.first_fault is not None and start <= b.first_fault <= stop
        else:
            status = status and text == "fault" and len(wheels) >= 14
        status = status and not repeats and "runtime error:" not in err
        return dict(verdict="PASS" if status else "CHECK", reads=len(wheels), nonzero=len(moving),
                    repeat_no_read=repeats, last_v=last[0] if last else "", last_w=last[1] if last else "",
                    motion_to_zero_ms=delta, reason=why, exit=p.returncode, response=text or
                    ("pending" if "final=pending" in err else ""), zero_blocked=dropped.count((0,0)),
                    late_heartbeat=hb, reconnect_exit=rc2, restart_nonzero=resume)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("result", type=Path)
    parser.add_argument("--rounds", type=int, default=5)
    a = parser.parse_args()
    if a.rounds < 1 or not all(os.getenv(k) for k in ("DXL_CPP","TB3_SOURCE")):
        parser.error("Set DXL_CPP and TB3_SOURCE, and choose at least one round")
    for k in ("DXL_CPP","TB3_SOURCE"):
        os.environ[k] = str(Path(os.environ[k]).resolve())
    with tempfile.TemporaryDirectory() as work:
        paths = {}
        for version, sha in REFS.items():
            root = Path(work) / version
            root.mkdir()
            archive = subprocess.check_output(["git","archive",sha,WD])
            subprocess.run(["tar","-xf","-","-C",root],input=archive,check=True)
            if version == "68":
                # #68 lacks this case. Inject exactly the missing sample before submit in test code.
                f = root / WD / "opencr/pty_trial.cpp"
                old = f.read_text()
                site = "if (!bridge.submit(std::move(in))) {"
                assert old.count(site) == 1
                f.write_text(old.replace(site, 'if (n == 9 && mode == "missing") in.sample.reset();\n        '+site))
            subprocess.run([sys.executable, "-B", Path(__file__).resolve(), "_build"],
                           cwd=root, check=True)
            paths[version] = root / "opencr/trial"
        mock = Path(WD)/"mock_opencr.py"
        assert (Path(work)/"68"/mock).read_bytes() == (Path(work)/"72"/mock).read_bytes()
        sys.path.insert(0, str(Path(work)/"72"))
        with a.result.open("x", newline="") as stream:
            writer = None
            check = 0
            for n in range(a.rounds):
                for i,name in enumerate(MODES):
                    for v in (("68","72") if (n+i)%2 == 0 else ("72","68")):
                        row = dict(round=n+1, version=v, case=name, **run(paths[v],name))
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=list(row))
                            writer.writeheader()
                        writer.writerow(row)
                        stream.flush()
                        check += row["verdict"] != "PASS"
                print(f"Round {n+1} complete, cumulative CHECK {check}",flush=True)
            return int(check > 0)


if __name__ == "__main__":
    if sys.argv[1:] == ["_build"]:
        sys.path.insert(0, os.getcwd())
        build()
    else:
        sys.exit(main())
