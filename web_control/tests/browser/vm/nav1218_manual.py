"""E_VM_TEST_NAV1218.md 3절 V1~V9 를 가이드 포트(E 8000, A 18766) 그대로 Playwright 로 재현.

사람이 보는 대신 화면 문구·버튼 상태를 읽고 캡처한다. R1·R2 는 curl 과 같은 HTTP 요청.
실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/vm/nav1218_manual.py ~/nav1218_shots/manual
"""
import json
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
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1",
           PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
RES, RAW = [], {}
E = httpx.Client(base_url="http://127.0.0.1:8000", trust_env=False, timeout=15)


def check(n, ok, d=""):
    RES.append((n, bool(ok), d)); print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if d else ""), flush=True)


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


def up(scenario):
    d = tempfile.mkdtemp(prefix="v1218_")
    a = subprocess.Popen([sys.executable, str(OP / "combined_mock.py"), "--database", f"{d}/a.sqlite", "--scenario", scenario],
                         cwd=REPO, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)
    e = subprocess.Popen([sys.executable, str(OP / "combined_web.py"), "--database", f"{d}/e.sqlite"],
                         cwd=REPO, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    wait(lambda: E.get("/api/config").status_code == 200, "E 기동")
    return d, (a, e)


def down(procs):
    for p in procs:
        p.terminate()          # Ctrl+C 와 같은 정상 종료
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            p.kill()


def text(pg):
    return pg.evaluate("document.body.innerText")


def shot(pg, n):
    pg.wait_for_timeout(1200); pg.screenshot(path=str(SHOTS / f"{n}.png"))


def order(pc):
    """PC 화면에서 주문 등록 (PICKUP_1 → DROP_1). 폼을 못 찾으면 같은 API 로 등록하고 적는다."""
    try:
        pc.select_option("select[name=pickup]", "PICKUP_1", timeout=3000)
        pc.select_option("select[name=dropoff]", "DROP_1", timeout=3000)
        pc.locator("button[type=submit]", has_text="주문 등록").first.click(timeout=3000)
        pc.wait_for_timeout(1500)
        return "PC 화면"
    except Exception as exc:
        E.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"})
        return f"API (화면 폼 조작 실패: {type(exc).__name__})"


with sync_playwright() as pw:
    br = pw.chromium.launch()
    # ---------------- 1차: hold
    d, procs = up("hold")
    try:
        cfg = E.get("/api/nav/config").json(); RAW["nav_config"] = cfg
        check("터미널3 nav/config backend=a_http a_url=18766", cfg.get("backend") == "a_http" and cfg.get("a_url") == "http://127.0.0.1:18766", json.dumps(cfg))
        pc = br.new_page(viewport=dict(width=1440, height=900)); pc.goto("http://localhost:8000/")
        ph = br.new_page(viewport=dict(width=780, height=360), is_mobile=True, has_touch=True); ph.goto("http://localhost:8000/navigate")
        pc.wait_for_timeout(3000)
        a_b, w_b = pc.locator("#a-badge"), pc.locator("#ws-badge")
        check("V1 '무적재 이동' 링크, A 연결·웹 연결 초록",
              pc.locator("a.navlink").is_visible() and "off" not in (a_b.get_attribute("class") or "") and "off" not in (w_b.get_attribute("class") or ""),
              f"A=[{a_b.inner_text()}|{a_b.get_attribute('class')}] 웹=[{w_b.inner_text()}|{w_b.get_attribute('class')}]")
        shot(pc, "V1_pc_header")
        how = order(pc)
        ph.wait_for_timeout(2000)
        check("V2 주문 등록만으로 휴대폰 이동 버튼 열림", not ph.locator("#go").is_disabled(), f"등록 방법={how}")
        ph.locator("#go").click()
        wait(lambda: "이동 중" in ph.locator("#where").inner_text(), "S1로 이동 중", 15)
        pc.wait_for_timeout(2500)
        lock = pc.locator("#run-lock").inner_text() if pc.locator("#run-lock").is_visible() else ""
        check("V3 휴대폰 'S1로 이동 중' + PC 실행 버튼 잠김·주황 줄 [화면 잠금]",
              pc.locator("#run-btn").is_disabled() and "무적재 이동 중" in lock and "미션 실행 잠금" in lock,
              f"휴대폰=[{ph.locator('#where').inner_text()}] PC=[{lock}]")
        shot(ph, "V3_phone_moving"); shot(pc, "V3_pc_locked")
        mid = E.get("/api/state").json()["a_state"]["mission_id"]
        r = E.post("/api/mission/run", json={"mission_id": mid}); RAW["R1"] = f"{r.text} [{r.status_code}]"
        st = E.get("/api/state").json()["a_state"]
        check("V4 R1 → outcome=rejected reason=owner_busy [A 거절], 실행 안 됨",
              r.json().get("outcome") == "rejected" and r.json().get("reason") == "owner_busy" and not st["run_authorized"], RAW["R1"])
        ph.locator("#cancel").click()
        ph.wait_for_timeout(400)
        mid_txt = ph.locator("#where").inner_text() + " / " + ph.locator("#say").inner_text()
        wait(lambda: "취소" in ph.locator("#where").inner_text(), "이동 취소됨", 15)
        pc.wait_for_timeout(2500)
        lock = pc.locator("#run-lock").inner_text() if pc.locator("#run-lock").is_visible() else ""
        ph.reload(); ph.wait_for_timeout(2500)
        after = text(ph)
        check("V5 취소 → PC '취소·실패로 끝나 재승인 대기 — 미션 실행 잠금', 새로고침 뒤 '이전 이동 취소·실패 — 재승인 대기' (12/21 문구)",
              "재승인 대기" in lock and "이전 이동 취소·실패" in after and "재승인 대기" in after,
              f"취소직후=[{mid_txt}] PC=[{lock}] 휴대폰새로고침=[{ph.locator('#lockline').inner_text()} | {ph.locator('#where').inner_text()}]")
        shot(ph, "V5_phone_canceled"); shot(pc, "V5_pc_locked")
        ctx2 = br.new_context(viewport=dict(width=780, height=360), is_mobile=True, has_touch=True)
        ph2 = ctx2.new_page(); ph2.goto("http://localhost:8000/navigate"); ph2.wait_for_timeout(3000)
        t2 = " ".join(text(ph2).split())
        check("V5b 새 휴대폰(저장 기록 없음) → '이전 이동 취소·실패 — 재승인 대기', 버튼 잠김",
              "이전 이동 취소·실패" in t2 and ph2.locator("#go").is_disabled(),
              f"[{ph2.locator('#where').inner_text()} | {ph2.locator('#lockline').inner_text()}]")
        shot(ph2, "V5b_new_phone")
    finally:
        down(procs)
    time.sleep(1)
    # ---------------- 2차: arrive
    d, procs = up("arrive")
    try:
        pc = br.new_page(viewport=dict(width=1440, height=900)); pc.goto("http://localhost:8000/")
        ph = br.new_page(viewport=dict(width=780, height=360), is_mobile=True, has_touch=True); ph.goto("http://localhost:8000/navigate")
        pc.wait_for_timeout(3000)
        how = order(pc)
        wait(lambda: not pc.locator("#run-btn").is_disabled(), "실행 버튼 열림", 15)
        pc.locator("#run-btn").click()
        wait(lambda: E.get("/api/nav/context").json()["blocked_reason"] == "owner_busy", "owner_busy", 15)
        ph.wait_for_timeout(2500)
        t = " ".join(text(ph).split())
        check("V6 휴대폰 '로봇이 물류 운행 중' + (새 이동 불가 또는 인계 할 일), 버튼 잠김 [화면 잠금]",
              ph.locator("#go").is_disabled() and "물류 운행 중" in t and ("새 이동을 요청할 수 없어요" in t or "확인해 주세요" in t),   # 인계 대기 중이면 할 일 안내 (16시 변경)
              f"등록={how} 문구=[{ph.locator('#where').inner_text()} | {ph.locator('#say').inner_text()} | {ph.locator('#lockline').inner_text()}]")
        shot(ph, "V6_phone_locked"); shot(pc, "V6_pc_running")
        r = E.post("/api/nav/commands", json={"command_id": "vm1218aaaaaaaaaaaaaaaaaaaaaaaaaa", "waypoint_id": "S1",
                                               "map_revision": "classroom-example-01"})
        RAW["R2"] = f"{r.text} [{r.status_code}]"
        check("V7 R2 → 409 conflict owner_busy [A 거절]", r.status_code == 409 and r.json().get("reason") == "owner_busy", RAW["R2"])
        # V8: PC 인계 버튼으로 끝까지
        seen, locked_always, clicks = set(), True, 0
        end = time.monotonic() + 150
        while time.monotonic() < end:
            a = E.get("/api/state").json()["a_state"]
            seen.add(a["mission_status"])
            if a["mission_status"] == "completed":
                break
            if a["waiting_confirmation"] or a["mission_status"] == "returning_home":
                if not ph.locator("#go").is_disabled():
                    locked_always = False
            if a["waiting_confirmation"]:
                if a["mission_status"] not in seen or clicks == 0:
                    shot(ph, f"V8_phone_handoff_wait_{clicks}")
                btn = pc.locator("[data-handoff]:not([disabled])").first
                try:
                    btn.click(timeout=2000); clicks += 1
                except Exception:
                    pass
            if a["mission_status"] == "returning_home" and "returning_shot" not in seen:
                seen.add("returning_shot"); shot(ph, "V8_phone_returning_home")
            time.sleep(1)
        done = E.get("/api/state").json()["a_state"]["mission_status"] == "completed"
        check("V8a PC 인계 버튼으로 완료까지 (인계 대기·HOME 복귀 중 휴대폰 계속 잠김)", done and locked_always,
              f"버튼클릭={clicks} 본상태={sorted(s for s in seen if s != 'returning_shot')} 잠김유지={locked_always}")
        wait(lambda: E.get("/api/nav/context").json()["blocked_reason"] is None, "해제", 15)
        ph.wait_for_timeout(2500)
        opened = not ph.locator("#go").is_disabled()
        shot(ph, "V8_phone_reopened"); shot(pc, "V8_pc_completed")
        if opened:
            ph.locator("#go").click()
            ok = wait(lambda: "도착" in ph.locator("#where").inner_text(), "S1 도착", 20)
        else:
            ok = False
        check("V8b 완료 뒤 휴대폰 이동 버튼 열림 → S1 요청 → 도착", opened and ok, ph.locator("#where").inner_text())
        shot(ph, "V8_phone_arrived")
        hp = br.new_page(viewport=dict(width=780, height=360)); r = hp.goto("http://localhost:8000/handoff"); hp.wait_for_timeout(2000)
        check("V9 /handoff 화면 열림", r.status == 200 and len(text(hp)) > 20, text(hp)[:80].replace("\n", " "))
        shot(hp, "V9_handoff")
    finally:
        down(procs)
    br.close()

(SHOTS / "manual_raw.json").write_text(json.dumps(RAW, ensure_ascii=False, indent=1), encoding="utf-8")
bad = [r for r in RES if not r[1]]
print(f"\n{len(RES) - len(bad)}/{len(RES)} PASS")
print("R1:", RAW.get("R1")); print("R2:", RAW.get("R2"))
