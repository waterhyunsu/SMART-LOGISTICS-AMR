"""사용자 실행 재현 + 적재함 잠금 + 인계↔무적재 화면 연결.

C1~C5: A 결합 MOCK(arrive) + E — 주문 PICKUP_1→DROP_1, DROP_1→HOME
C6~C8: E 단독 MOCK(센서 조작 가능) — 완료 뒤 칸에 짐이 남은 경우
실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/vm/nav1218_cargo.py ~/nav1218_shots/cargo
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
OP = REPO / "experiments/classroom_prep/operator"
SHOTS = Path(sys.argv[1]); SHOTS.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
RES = []


def navopen(pg):
    """12/21 부터 인계 화면은 '무적재 이동 ›' 버튼을 눌러야 이동 조작이 펼쳐진다 (전엔 저절로). 버튼이 있으면 누르고 펼쳐졌는지."""
    if pg.locator("#navgo").is_visible():
        pg.locator("#navgo").click(); pg.wait_for_timeout(1500)
    return pg.locator("#navframe").is_visible()


def check(n, ok, d=""):
    RES.append(bool(ok)); print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if d else ""), flush=True)


def wait(f, what, t=30):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            if f():
                return True
        except Exception:
            pass
        time.sleep(.3)
    raise TimeoutError(what)


def visible(pg, sel):
    return pg.locator(sel).is_visible()


def shot(pg, n):
    pg.wait_for_timeout(800); pg.screenshot(path=str(SHOTS / f"{n}.png"))


with sync_playwright() as pw:
    br = pw.chromium.launch()
    # ------------------------------------------------ 결합 MOCK
    d = tempfile.mkdtemp(prefix="cargo_")
    AP, EP = 18841, 8841
    a = subprocess.Popen([sys.executable, str(OP / "combined_mock.py"), "--database", f"{d}/a.sqlite", "--port", str(AP)],
                         cwd=REPO, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)
    e = subprocess.Popen([sys.executable, str(OP / "combined_web.py"), "--database", f"{d}/e.sqlite", "--port", str(EP), "--a-port", str(AP)],
                         cwd=REPO, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    E = httpx.Client(base_url=f"http://127.0.0.1:{EP}", trust_env=False, timeout=10)
    try:
        wait(lambda: E.get("/api/config").status_code == 200, "E 기동")
        nav = br.new_page(viewport=dict(width=780, height=360)); nav.goto(f"http://127.0.0.1:{EP}/navigate")
        ho = br.new_page(viewport=dict(width=780, height=360)); ho.goto(f"http://127.0.0.1:{EP}/handoff")
        nav.wait_for_timeout(2500)
        check("C0 주문 없음: 인계 화면 안에 무적재 이동 조작, 무적재 화면 열림", navopen(ho) and not nav.locator("#go").is_disabled())
        mid = E.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()["mission_id"]
        E.post("/api/job-requests", json={"pickup": "DROP_1", "dropoff": "HOME"})
        time.sleep(1.5)
        r = E.post("/api/mission/run", json={"mission_id": mid}).json()
        check("C1 물류 실행 accepted", r.get("outcome") == "accepted", str(r))
        seq, nav_open, tonav_seen, tohand_ok, shots = [], [], [], [], 0
        t_run = time.monotonic()
        end = time.monotonic() + 150
        while time.monotonic() < end:
            st = E.get("/api/state").json()["a_state"]
            if st["mission_status"] == "completed":
                break
            if not nav.locator("#go").is_disabled():
                nav_open.append(f'{round(time.monotonic() - t_run, 1)}s {st["mission_status"]} wait={st["waiting_confirmation"]} lock={nav.locator("#lockline").inner_text()!r}')
            else:
                nav_open.append(None)
            tonav_seen.append(navopen(ho))
            tohand_ok.append(visible(nav, "#tohandoff"))
            g = st.get("current_goal")
            if st["waiting_confirmation"] and g:
                step = next(x for x in st["steps"] if x["step_id"] == g["step_id"])
                seq.append(f'{step["waypoint_id"]}:{step["kind"]}')
                if shots < 4:
                    shot(ho, f"C_handoff_{shots}_{step['waypoint_id']}_{step['kind']}"); shot(nav, f"C_nav_{shots}"); shots += 1
                E.post("/api/handoffs", json={"mission_id": mid, "step_id": g["step_id"]})
                time.sleep(1)
            time.sleep(.4)
        print("   인계 순서:", " → ".join(seq))
        check("C2 DROP_1에서 하역(주문1)이 적재(주문2)보다 먼저",
              seq == ["PICKUP_1:PICKUP", "DROP_1:DROPOFF", "DROP_1:PICKUP", "HOME:DROPOFF"], " → ".join(seq))
        opened = [x for x in nav_open if x]
        late = [x for x in opened if float(x.split("s")[0]) > 0.3]
        check("C3 [화면 잠금] 물류 실행 응답 후 0.3초 안에 무적재 잠김, 그 뒤 계속 잠김", nav_open and not late, f"열린 순간={opened}")
        check("C4 물류 중 인계 화면에 '무적재 이동' 버튼 없음 / 무적재 화면에 '적재·하역 화면으로' 버튼",
              not any(tonav_seen) and tohand_ok and all(tohand_ok[2:]), f"tonav={sum(tonav_seen)} tohandoff={sum(tohand_ok)}/{len(tohand_ok)}")
        wait(lambda: E.get("/api/state").json()["a_state"]["mission_status"] == "completed", "완료")
        wait(lambda: not nav.locator("#go").is_disabled(), "무적재 열림", 15)
        ho.wait_for_timeout(1500)
        check("C5 완료·칸 빔 → 무적재 열림, 인계 화면 안에 이동 조작", navopen(ho) and not visible(nav, "#tohandoff"))
        shot(ho, "C5_handoff_done"); shot(nav, "C5_nav_open")
        fr = ho.frame_locator("#navframe")
        check("C5b 인계 화면(주소 그대로)에서 바로 이동 버튼", ho.url.endswith("/handoff") and not fr.locator("#go").is_disabled()
              and ho.locator("body > header .title").inner_text() == "무적재 이동", fr.locator("#go").inner_text())
    finally:
        for p in (e, a):
            p.terminate(); p.wait(10)
    # ------------------------------------------------ E 단독 MOCK (센서 조작)
    EP2 = 8842
    d2 = tempfile.mkdtemp(prefix="cargo2_")
    env2 = dict(os.environ, NO_PROXY="127.0.0.1", RUN_MODE="MOCK", NAV_MODE="MOCK", AUTO_SYNC="1", DB_PATH=f"{d2}/e.sqlite")
    env2.pop("PYTHONPATH", None)
    u = subprocess.Popen([sys.executable, "-m", "uvicorn", "app.main:app", "--port", str(EP2)], cwd=REPO / "web_control",
                         env=env2, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    E2 = httpx.Client(base_url=f"http://127.0.0.1:{EP2}", trust_env=False, timeout=10)
    try:
        wait(lambda: E2.get("/api/config").status_code == 200, "E 단독 기동")
        E2.post("/api/nav/mock/ready", json={"ok": True})
        en = E2.post("/api/mock/sensors", json={"enabled": True}).json()
        print("   센서:", en)
        mid = E2.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()["mission_id"]
        time.sleep(1.5)
        E2.post("/api/mission/run", json={"mission_id": mid})
        end = time.monotonic() + 120
        while time.monotonic() < end and E2.get("/api/state").json()["a_state"]["mission_status"] != "completed":
            st = E2.get("/api/state").json()["a_state"]
            if st["waiting_confirmation"] and st.get("current_goal"):
                E2.post("/api/handoffs", json={"mission_id": mid, "step_id": st["current_goal"]["step_id"]}); time.sleep(1)
            time.sleep(.4)
        nav = br.new_page(viewport=dict(width=780, height=360)); nav.goto(f"http://127.0.0.1:{EP2}/navigate")
        ho = br.new_page(viewport=dict(width=780, height=360)); ho.goto(f"http://127.0.0.1:{EP2}/handoff")
        wait(lambda: not nav.locator("#go").is_disabled(), "완료 뒤 열림", 15)
        check("C6 완료·칸 빔 → 무적재 열림", True)
        r = E2.post("/api/mock/sensors", json={"auto": False}); r = E2.post("/api/mock/sensors", json={"slot": 1, "value": True})
        print("   칸1 감지:", r.status_code, r.text[:120])
        nav.wait_for_timeout(3000); ho.wait_for_timeout(1000)
        t = nav.locator("#where").inner_text()
        check("C7 [화면 잠금] 완료 뒤 1번 칸에 짐 → 무적재 잠김·'적재함에 짐이 있어요'·인계 화면 버튼",
              nav.locator("#go").is_disabled() and "적재함에 짐" in t and visible(nav, "#tohandoff") and not navopen(ho),
              f"{t} | {nav.locator('#lockline').inner_text()} | tonav={visible(ho, '#navframe')}")
        shot(nav, "C7_nav_cargo"); shot(ho, "C7_handoff_cargo")
        r = E2.post("/api/nav/commands", json={"command_id": "c9" + "0" * 30, "waypoint_id": "S1", "map_revision": "classroom-example-01"})
        ctx9 = E2.get("/api/nav/context").json()
        check("C9 [E 거절] 짐 있을 때 직접 API 무적재 → 409 cargo_on_board, 로봇 이동 없음",
              r.status_code == 409 and r.json().get("reason") == "cargo_on_board" and ctx9["active_command_id"] is None, f"{r.status_code} {r.text}")
        E2.post("/api/mock/sensors", json={"slot": 1, "value": None})
        nav.wait_for_timeout(2500)
        r = E2.post("/api/nav/commands", json={"command_id": "c9" + "1" * 30, "waypoint_id": "S1", "map_revision": "classroom-example-01"})
        check("C10 센서 값 모름 → 화면 '적재함 상태 확인 필요' + 직접 API 409 cargo_unknown",
              "적재함 상태 확인 필요" in nav.locator("#where").inner_text() and r.status_code == 409 and r.json().get("reason") == "cargo_unknown",
              f"{nav.locator('#where').inner_text()} | {r.status_code} {r.text}")
        E2.post("/api/mock/sensors", json={"slot": 1, "value": False})
        wait(lambda: not nav.locator("#go").is_disabled(), "칸 비우면 열림", 10)
        ho.wait_for_timeout(1500)
        check("C8 칸 비우면 다시 열림, 인계 화면 안 이동 조작 다시 보임", navopen(ho))
        r = E2.post("/api/nav/commands", json={"command_id": "c9" + "2" * 30, "waypoint_id": "S1", "map_revision": "classroom-example-01"})
        check("C11 칸 비운 뒤 직접 API 무적재 → 200 접수", r.status_code == 200, f"{r.status_code} {r.text[:120]}")
    finally:
        u.terminate(); u.wait(10)
    br.close()
print(f"\n{sum(RES)}/{len(RES)} PASS")
