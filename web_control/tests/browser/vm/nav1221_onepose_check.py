"""로봇 위치 하나 확인: 무적재 S1 → 물류 위치도 S1 / 물류 운행 → 무적재 위치도 따라감. 빈 포트."""
import os, signal, socket, subprocess, sys, tempfile, time
from pathlib import Path
TOOLS = Path(__file__).resolve().parents[3] / "tools" / "classroom"   # 강의실 지도 시험 도구 (지도는 ~/maps, 저장소 밖)
import httpx
from playwright.sync_api import sync_playwright
REPO = Path(__file__).resolve().parents[4]; T = TOOLS; OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
def port():
    with socket.socket() as s: s.bind(("127.0.0.1", 0)); return s.getsockname()[1]
def wait(f, w, t=40):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            v = f()
            if v: return v
        except Exception: pass
        time.sleep(0.25)
    raise TimeoutError(w)
R = []
def ck(n, ok, d=""): R.append(ok); print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if d else ""), flush=True)
d = Path(tempfile.mkdtemp(prefix="onepose_")); ap, ep = port(), port()
a = subprocess.Popen([sys.executable, str(T/"combined_mock_sensors.py"), "--database", str(d/"a.sqlite"), "--port", str(ap), "--auto"], cwd=REPO, env=ENV, stdout=open(d/"a.log","w"), stderr=subprocess.STDOUT)
time.sleep(2)
e = subprocess.Popen([sys.executable, str(T/"combined_web_classroom.py"), "--database", str(d/"e.sqlite"), "--port", str(ep), "--a-port", str(ap)], cwd=REPO, env=ENV, stdout=open(d/"e.log","w"), stderr=subprocess.STDOUT)
E = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
log = lambda: E.get("/api/state").json()["a_state"]["robot"]
nav = lambda: E.get("/api/nav/context").json()["current_pose"]
same = lambda: abs(log()["x"] - nav()["x_m"]) < 1e-3 and abs(log()["y"] - nav()["y_m"]) < 1e-3
try:
    ctx = wait(lambda: (lambda c: c if c.get("mode") == "MOCK" else None)(E.get("/api/nav/context").json()), "E")
    ck("P1 시작: 물류·무적재 위치 같음 (HOME)", same(), f"물류 {log()} / 무적재 {nav()}")
    E.post("/api/nav/commands", json={"command_id": os.urandom(16).hex(), "waypoint_id": "S1", "map_revision": ctx["map_revision"]})
    wait(lambda: nav()["x_m"] == 1.8, "무적재 S1", 20); time.sleep(1)
    ck("P2 무적재로 S1 → 물류 위치도 S1", same() and log().get("at") == "S1", f"물류 {log()} / 무적재 {nav()}")
    E.post("/api/job-requests", json={"pickup": "G1", "dropoff": "S2"}); time.sleep(4)
    mid = E.get("/api/state").json()["a_state"]["mission_id"]
    print("run", E.post("/api/mission/run", json={"mission_id": mid}).json())
    samples = []
    for _ in range(12):
        time.sleep(0.5); samples.append(same())
    wait(lambda: not log().get("moving_to"), "물류 정지", 30); time.sleep(0.6)
    ck("P3 물류로 움직인 뒤 무적재 위치도 같은 곳 (움직이는 중엔 0.2초 주기라 잠깐 어긋날 수 있음)", same(), f"이동 중 일치 {sum(samples)}/12 · 물류 {log()} / 무적재 {nav()}")
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        pc = br.new_page(viewport=dict(width=1440, height=900)); pc.goto(f"http://127.0.0.1:{ep}/"); pc.wait_for_timeout(2500)
        nv = br.new_page(viewport=dict(width=780, height=360)); nv.goto(f"http://127.0.0.1:{ep}/navigate?embed=1"); nv.wait_for_timeout(2500)
        pc.locator("#map").screenshot(path=str(OUT/"pc_map.png")); nv.screenshot(path=str(OUT/"nav_map.png"))
        print("PC:", pc.locator("#robot-text").inner_text(), "| 무적재:", nv.locator("#maptag").inner_text())
        br.close()
finally:
    e.send_signal(signal.SIGINT); a.send_signal(signal.SIGINT); e.wait(10); a.wait(10)
print(f"{sum(R)}/{len(R)} PASS")
