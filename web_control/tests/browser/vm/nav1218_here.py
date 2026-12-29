"""휴대폰 '현재 위치' 지점 표시가 옛 값으로 남지 않는지 (같은 포트·같은 브라우저 저장소).

실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/vm/nav1218_here.py ~/nav1218_shots/here
"""
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import httpx
from playwright.sync_api import sync_playwright

REPO = Path(__file__).resolve().parents[4]
TOOLS = REPO / "web_control/tools/classroom"   # 강의실 지도·지점으로 띄운다 (지도가 없으면 지점 이름을 단정하지 않음 — nav1218_z)
SHOTS = Path(sys.argv[1]); SHOTS.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
AP, EP = 18831, 8831
E = httpx.Client(base_url=f"http://127.0.0.1:{EP}", trust_env=False, timeout=10)
RES = []


def check(n, ok, d=""):
    RES.append(ok); print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if d else ""), flush=True)


def wait(f, what, t=20):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            if f():
                return True
        except Exception:
            pass
        time.sleep(.3)
    raise TimeoutError(what)


def up():
    d = tempfile.mkdtemp(prefix="here_")
    a = subprocess.Popen([sys.executable, str(TOOLS / "combined_mock_sensors.py"), "--database", f"{d}/a.sqlite", "--port", str(AP)],
                         cwd=REPO, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)
    e = subprocess.Popen([sys.executable, str(TOOLS / "combined_web_classroom.py"), "--database", f"{d}/e.sqlite", "--port", str(EP), "--a-port", str(AP)],
                         cwd=REPO, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    wait(lambda: E.get("/api/config").status_code == 200, "E 기동")
    return a, e


def down(ps):
    for p in ps:
        p.terminate(); p.wait(10)


here = lambda pg: pg.locator("#here").inner_text()

with sync_playwright() as pw:
    br = pw.chromium.launch()
    ctx = br.new_context(viewport=dict(width=780, height=360), has_touch=True)   # 저장소를 계속 같이 씀
    ps = up()
    try:
        ph = ctx.new_page(); ph.goto(f"http://127.0.0.1:{EP}/navigate"); ph.wait_for_timeout(2000)
        check("H1 시작: 로봇이 HOME 좌표 → 현재 위치 HOME", here(ph) == "HOME", here(ph))
        ph.locator("#stops button", has_text="S1").click(); ph.locator("#go").click()
        wait(lambda: "도착" in ph.locator("#where").inner_text(), "S1 도착")
        ph.wait_for_timeout(2500)
        check("H2 S1 도착 → 현재 위치 S1", here(ph) == "S1", here(ph))
        ph.reload(); ph.wait_for_timeout(2500)
        check("H3 새로고침해도 S1 (로봇이 그대로)", here(ph) == "S1", here(ph))
        ph.screenshot(path=str(SHOTS / "H3_s1.png"))
        wait(lambda: not ph.locator("#home").is_disabled(), "HOME 버튼", 10)
        ph.locator("#home").click()
        wait(lambda: "HOME" in ph.locator("#where").inner_text() and "도착" in ph.locator("#where").inner_text(), "HOME 도착")
        ph.wait_for_timeout(2500)
        check("H4 HOME 도착 → 현재 위치 HOME", here(ph) == "HOME", here(ph))
        ph.locator("#stops button", has_text="S1").click(); ph.locator("#go").click()
        wait(lambda: "도착" in ph.locator("#where").inner_text() and "S1" in ph.locator("#where").inner_text(), "S1 다시 도착")
        ph.wait_for_timeout(2500)
        check("H5 다시 S1 도착 → S1", here(ph) == "S1", here(ph))
    finally:
        down(ps)
    time.sleep(1)
    ps = up()   # 새 DB: 로봇은 HOME 좌표에서 시작
    try:
        ph = ctx.new_page(); ph.goto(f"http://127.0.0.1:{EP}/navigate"); ph.wait_for_timeout(3500)
        check("H6 서버 새로 시작(로봇 HOME) → 옛 S1 이 아니라 HOME", here(ph) == "HOME", here(ph))
        ph.screenshot(path=str(SHOTS / "H6_after_restart.png"))
        ph.evaluate("localStorage.setItem('moveit.navigate.v1', JSON.stringify({mine: null, lastArrived: 'S1'}))")
        ph.reload(); ph.wait_for_timeout(2500)
        check("H7 예전 형식 저장값(도착 좌표 없음) → S1 이 아니라 HOME", here(ph) == "HOME", here(ph))
    finally:
        down(ps)
    br.close()
print(f"\n{sum(RES)}/{len(RES)} PASS")
