"""Additional PTY check. Never assume an independent brake between processes."""
import csv
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from compare_pty import REFS, WD


def probe(binary):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    with MockOpenCR() as b:
        assert b.port.startswith("/dev/pts/")
        cmd = [binary, str(b._slave)]
        with subprocess.Popen([*cmd, "normal"], pass_fds=(b._slave,), stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True) as process:
            try:
                deadline = time.monotonic() + 4
                while not any(v or w for _,v,w in b.commands):
                    if process.poll() is not None or time.monotonic() > deadline:
                        return ["","","","","","","CHECK"]
                    time.sleep(.002)
            finally:
                if process.poll() is None:
                    process.kill()
                process.wait()
        time.sleep(.3)
        held = b.commands[-1][1:]
        old = len(b.commands)
        velocity = tuple(b._velocity)
        attempt = subprocess.run([*cmd,"reconnect"], pass_fds=(b._slave,), timeout=6,
                                 capture_output=True,text=True)
        time.sleep(.05)
        extra = b.commands[old:]
        nz = sum(bool(v or w) for _,v,w in extra)
        blocked = (process.returncode == -signal.SIGKILL and held == (2,3)
                   and all(velocity) and extra and nz == 0 and attempt.returncode == 0
                   and attempt.stdout.strip() == "fault")
        return [*held,int(any(velocity)),len(extra),nz,attempt.returncode,"PASS" if blocked else "CHECK"]


def main():
    with tempfile.TemporaryDirectory() as work, open(sys.argv[1],"x",newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("round version retained_v retained_w wheel_nonzero reconnect_writes restart_nonzero exit verdict".split())
        for k in ("DXL_CPP","TB3_SOURCE"):
            os.environ[k] = str(Path(os.environ[k]).resolve())
        for v, sha in REFS.items():
            root = Path(work)/v
            root.mkdir()
            archive = subprocess.check_output(["git","archive",sha,WD])
            subprocess.run(["tar","-xf","-","-C",root],input=archive,check=True)
            subprocess.run([sys.executable,"-B",Path(__file__).with_name("compare_pty.py").resolve(),"_build"],
                           cwd=root,check=True)
        sys.path.insert(0,str(Path(work)/"72"))
        checks = 0
        for n in range(3):
            for v in (("68","72") if n%2 == 0 else ("72","68")):
                row = [n+1,v,*probe(Path(work)/v/"opencr/trial")]
                writer.writerow(row)
                stream.flush()
                print(*row)
                checks += row[-1] == "CHECK"
        return int(checks>0)


if __name__ == "__main__":
    sys.exit(main())
