"""Three synthetic counterexamples on copied PTY *test* entry points only."""
import csv
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from compare_pty import REFS, WD

SDK = r"""
using RealSDK = robotis::turtlebot3::DynamixelSDKWrapper;
struct SDK : RealSDK {
  using RealSDK::RealSDK;
  std::atomic<int> target{0};
  template<class Select>
  bool write_guarded(Select select) {
    int delay = target.exchange(0);
    if (delay == 1) {
      std::cerr << "INJECT before_select" << std::endl;
      std::this_thread::sleep_for(301ms);
    }
    const bool ok = RealSDK::write_guarded(select);
    if (delay == 2 && ok) {
      std::cerr << "INJECT after_ack" << std::endl;
      std::this_thread::sleep_for(294ms);
    }
    return ok;
  }
};
"""


def stage(root, sha):
    archive = subprocess.check_output(["git","archive",sha,WD])
    subprocess.run(["tar","-xf","-","-C",root],input=archive,check=True)
    f = root / WD / "opencr/pty_trial.cpp"
    old = f.read_text()
    for site, insert in [
        ("using SDK = robotis::turtlebot3::DynamixelSDKWrapper;", SDK),
        ("if (!bridge.submit(std::move(in))) {", """
        const std::string probe(std::getenv("C_PTY_PROBE"));
        if (n == 6 && probe == "before_select") sdk.target = 1;
        if (n == 17 && probe == "after_ack") sdk.target = 2;
        if (!bridge.submit(std::move(in))) {"""),
        ("if (!n) bridge.start();", """
        if (!n) bridge.start();
        if ((n == 6 && probe == "before_select") || (n == 17 && probe == "after_ack"))
          std::this_thread::sleep_for(330ms);"""),
        ("const auto outcome = !f.velocity", """
          if (probe == "old_report" && report && report->last_read_at < f.start.mono)
            std::cerr << "INJECT old_report" << std::endl;
          const auto outcome = !f.velocity"""),
        ("[&] { return bridge.report(); }", '[&] { return probe == "old_report" ? report : bridge.report(); }')
    ]:
        assert old.count(site) == 1, site
        old = old.replace(site,insert)
    f.write_text(old)
    subprocess.run([sys.executable,"-B",Path(__file__).with_name("compare_pty.py").resolve(),"_build"],
                   cwd=root,check=True)


def probe(binary, name):
    from experiments.command_watchdog.mock_opencr import MockOpenCR
    with MockOpenCR() as board:
        assert board.port.startswith("/dev/pts/")
        mode = "left" if name == "before_select" else "coast"
        board.hold_wheels = mode == "coast"
        result = subprocess.run([binary,str(board._slave),mode],pass_fds=(board._slave,),
                                capture_output=True,text=True,timeout=6,
                                env=dict(os.environ,C_PTY_PROBE=name))
        time.sleep(.04)
        commands = list(board.commands)
        evidence = f"INJECT {name}" in result.stderr
        reason = re.search(r"(?:guard reason |COAST final=\S+ reason=)(\d+)",result.stderr)
        reason = reason.group(1) if reason else ""
        n = sum(bool(v or w) for _,v,w in commands)
        zero = bool(commands and commands[-1][1:] == (0,0))
        status = evidence and zero and "confirmed" not in result.stdout
        if name == "before_select":
            status &= not n and reason == "2" and result.returncode in (0,12)
        if name == "after_ack":
            status &= bool(n and reason == "3" and result.stdout.strip() == "fault" and result.returncode == 0)
        if name == "old_report":
            status &= bool(n and "final=final_read_missing" in result.stderr and result.returncode == 23)
        return [int(evidence),len(board.wheels),n,int(zero),reason,result.returncode,"PASS" if status else "CHECK"]


def main():
    checks = 0
    for k in ("DXL_CPP","TB3_SOURCE"):
        os.environ[k] = str(Path(os.environ[k]).resolve())
    with tempfile.TemporaryDirectory() as tmp, open(sys.argv[1],"x",newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("round version case injected reads nonzero last_zero reason exit verdict".split())
        for v,sha in REFS.items():
            root = Path(tmp)/v
            root.mkdir()
            stage(root,sha)
        sys.path.insert(0,str(Path(tmp)/"72"))
        for i in range(3):
            for name in ("before_select","after_ack","old_report"):
                for v in (("68","72") if i%2==0 else ("72","68")):
                    row = [i+1,v,name,*probe(Path(tmp)/v/"opencr/trial",name)]
                    writer.writerow(row)
                    stream.flush()
                    print(*row,flush=True)
                    checks += row[-1] == "CHECK"
    return int(checks>0)


if __name__ == "__main__":
    sys.exit(main())
