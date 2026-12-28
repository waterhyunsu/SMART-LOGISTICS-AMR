"""인계 화면(메인) + '무적재 이동' 버튼 → 같은 화면 안에서 이동. 결합 MOCK(빈 포트), 사용자 서버와 겹치지 않음."""
import os, signal, socket, subprocess, sys, tempfile, time
from pathlib import Path
import httpx
from playwright.sync_api import sync_playwright
REPO, OUT = Path(sys.argv[1]), Path(sys.argv[2]); OUT.mkdir(parents=True, exist_ok=True)
SC = sys.argv[3] if len(sys.argv) > 3 else "arrive"
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
def port():
    with socket.socket() as s: s.bind(("127.0.0.1", 0)); return s.getsockname()[1]
def wait(f, w, t=30):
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
d = Path(tempfile.mkdtemp(prefix="hbtn_")); ap, ep = port(), port()
a = subprocess.Popen([sys.executable, "experiments/classroom_prep/operator/combined_mock.py", "--database", str(d/"a.sqlite"), "--scenario", SC, "--port", str(ap)],
                     cwd=REPO, env=ENV, stdout=open(d/"a.log","w"), stderr=subprocess.STDOUT)
e = subprocess.Popen([sys.executable, "experiments/classroom_prep/operator/combined_web.py", "--database", str(d/"e.sqlite"), "--port", str(ep), "--a-port", str(ap)],
                     cwd=REPO, env=ENV, stdout=open(d/"e.log","w"), stderr=subprocess.STDOUT)
E = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
try:
    wait(lambda: E.get("/api/nav/context").json().get("mode") == "MOCK", "E")
    with sync_playwright() as pw:
        br = pw.chromium.launch(); pg = br.new_page(viewport=dict(width=780, height=360))
        pg.goto(f"http://127.0.0.1:{ep}/handoff"); pg.wait_for_timeout(3000)
        fr = lambda: pg.frame_locator("#navframe")
        ck("H1 메인 = 인계 화면 (이동 조작 숨김)", pg.locator("#navframe").is_hidden() and pg.locator("body > header .title").inner_text() == "수하물 인계")
        ck("H2 대기·빈 칸이면 '무적재 이동' 버튼 보임", pg.locator("#navgo").is_visible(), pg.locator("#navgo").inner_text())
        pg.screenshot(path=str(OUT/"H_main.png"))
        ck("H3 화면 넘침 없음", pg.evaluate("document.documentElement.scrollHeight<=innerHeight+1 && document.documentElement.scrollWidth<=innerWidth"))
        pages0 = len(br.contexts[0].pages)
        pg.locator("#navgo").click(); pg.wait_for_timeout(1500)
        ck("H4 버튼 → 같은 화면 안에 이동 조작 (새 창 없음)", pg.locator("#navframe").is_visible() and len(br.contexts[0].pages) == pages0 and pg.locator("body > header .title").inner_text() == "무적재 이동")
        pg.wait_for_timeout(1500); ck("H5 이동 요청 아래 '← 인계 화면' 보임 (머리줄엔 없음)", fr().locator("#back").is_visible() and pg.locator("#navback").count() == 0)
        pg.screenshot(path=str(OUT/"H_nav_open.png"))
        wait(lambda: fr().locator("#go").is_enabled(), "이동 버튼")
        fr().locator("#go").click(); pg.wait_for_timeout(1200)
        if SC == "hold":
            pg.wait_for_timeout(800); ck("H6 이동 중: 돌아가기 대신 그 자리에 '이동 취소'", fr().locator("#back").is_hidden() and fr().locator("#cancel").is_visible())
            pg.screenshot(path=str(OUT/"H_moving.png"))
            pg.reload(); pg.wait_for_timeout(4000)
            ck("H7 이동 중 새로고침 → 자동으로 이동 조작 펼침 (취소 버튼)", pg.locator("#navframe").is_visible() and fr().locator("#cancel").is_visible())
            pg.screenshot(path=str(OUT/"H_moving_reload.png"))
        else:
            wait(lambda: "도착" in fr().locator("#where").inner_text(), "도착", 30); pg.wait_for_timeout(1500)
            ck("H6 도착 뒤 돌아가기 보임", fr().locator("#back").is_visible(), fr().locator("#where").inner_text())
            pg.screenshot(path=str(OUT/"H_arrived.png"))
            fr().locator("#back").click(); pg.wait_for_timeout(1200)
            ck("H7 '← 인계 화면' → 메인 복귀, 버튼 다시 보임", pg.locator("#navframe").is_hidden() and pg.locator("#navgo").is_visible())
            mid = E.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json().get("mission_id")
            pg.wait_for_timeout(3000)
            ck("H8a 주문 등록만(실행 전)은 버튼 유지 (등록 ≠ 실행)", pg.locator("#navgo").is_visible())
            E.post("/api/mission/run", json={"mission_id": mid or E.get('/api/state').json()['a_state']['mission_id']})
            pg.wait_for_timeout(3000)
            ck("H8b 물류 실행 중 → 버튼 숨김 (인계 화면만)", pg.locator("#navgo").is_hidden() and pg.locator("#navframe").is_hidden(), pg.locator("#where").inner_text())
            pg.screenshot(path=str(OUT/"H_logistics.png"))
        br.close()
finally:
    e.send_signal(signal.SIGINT); a.send_signal(signal.SIGINT); e.wait(10); a.wait(10)
print(f"{sum(R)}/{len(R)} PASS")
