"""A 결합 MOCK(combined_mock.py) + E(combined_web.py) 무적재·물류 점유 시나리오.

실행 (저장소 루트에서):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/combined_scenarios.py [캡처 폴더]

A·E 를 매번 새 DB 로 띄운다. 기본 물류 MOCK 은 켜지 않는다. 실차·ROS·Nav2·SIM 없음 (MOCK 결과).
'화면 잠금' = E 화면이 버튼을 막은 것, 'A 거절' = 버튼을 우회한 직접 API 요청을 A 가 거절한 것.
"""
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Barrier

import httpx
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[3]
OP = ROOT / "experiments/classroom_prep/operator"
SHOTS = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/combined_shots")
SHOTS.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, NO_PROXY="127.0.0.1", PYTHONPATH=os.pathsep.join(
    str(ROOT / p) for p in ("ros2_ws/src/mission_manager", "web_control")))
PC, PHONE = dict(width=1440, height=900), dict(width=780, height=360)
RESULTS, LOG = [], []


def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(("PASS " if ok else "FAIL ") + name + (f"  — {detail}" if detail else ""), flush=True)


def note(label, r):
    body = r.json() if r.headers.get("content-type", "").startswith("application/json") else r.text
    LOG.append({"step": label, "status": r.status_code, "body": body})
    return r


class Pair:
    """A(combined_mock) 와 E(combined_web) 한 쌍."""

    def __init__(self, scenario):
        self.dir = Path(tempfile.mkdtemp(prefix="comb_"))
        self.scenario, self.a_port, self.e_port = scenario, port(), port()
        self.a_proc = self.e_proc = None
        self.start_a()
        self.e_proc = subprocess.Popen(
            [sys.executable, str(OP / "combined_web.py"), "--database", str(self.dir / "e.sqlite"),
             "--port", str(self.e_port), "--a-port", str(self.a_port)],
            env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.e = httpx.Client(base_url=f"http://127.0.0.1:{self.e_port}", trust_env=False, timeout=10)
        self.a = httpx.Client(base_url=f"http://127.0.0.1:{self.a_port}", trust_env=False, timeout=10)
        self.wait(lambda: self.e.get("/api/config").status_code == 200, "E 기동")

    def start_a(self):
        self.a_proc = subprocess.Popen(
            [sys.executable, str(OP / "combined_mock.py"), "--database", str(self.dir / "a.sqlite"),
             "--scenario", self.scenario, "--port", str(self.a_port)],
            env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        c = httpx.Client(base_url=f"http://127.0.0.1:{self.a_port}", trust_env=False, timeout=2)
        self.wait(lambda: c.get("/v1/state").status_code == 200, "A 기동")

    def stop_a(self):
        self.a_proc.terminate()
        self.a_proc.wait(timeout=10)

    @staticmethod
    def wait(cond, what, t=15):
        end = time.monotonic() + t
        while time.monotonic() < end:
            try:
                if cond():
                    return True
            except httpx.HTTPError:
                pass
            time.sleep(.2)
        raise TimeoutError(what)

    def url(self, path):
        return f"http://127.0.0.1:{self.e_port}{path}"

    def state(self):
        return self.e.get("/api/state").json()

    def ctx(self):
        return self.e.get("/api/nav/context").json()

    def order(self):
        r = note("주문 등록", self.e.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}))
        return r.json()["mission_id"]

    def nav(self, cid, wp="S1", label="무적재 접수 (E 직접 API)"):
        rev = "classroom-example-01"                     # A 가 꺼져 있어도 같은 요청을 만들 수 있게 고정 (A MOCK 지도)
        return note(label, self.e.post("/api/nav/commands", json={"command_id": cid, "waypoint_id": wp, "map_revision": rev}))

    def run(self, mid, label="물류 실행 (E 직접 API)"):
        return note(label, self.e.post("/api/mission/run", json={"mission_id": mid}))

    def close(self):
        for p in (self.e_proc, self.a_proc):
            if p and p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()


def cid(n):
    return f"{n:032x}"


def shot(page, name):
    page.wait_for_timeout(1500)
    page.screenshot(path=str(SHOTS / f"{name}.png"))


def run_btn(page):
    b = page.locator("#run-btn")
    return b.is_disabled(), page.locator("#run-lock").inner_text() if page.locator("#run-lock").is_visible() else ""


def nav_buttons(page):
    return page.evaluate("""() => [...document.querySelectorAll('button')].filter(b => b.offsetParent)
        .map(b => ({t: b.innerText.trim().replace(/\\s+/g,' '), d: b.disabled}))""")


def case_nav_first(br):
    p = Pair("hold")
    try:
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        mid = p.order()
        check("1-0 주문 등록만으로는 점유 안 함", p.ctx()["blocked_reason"] is None and p.ctx()["active_command_id"] is None)
        r = p.nav(cid(0x101))
        check("1-1 무적재 접수 200 ACCEPTED", r.status_code == 200 and r.json()["state"] in ("ACCEPTED", "NAVIGATING"))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "PC 잠금")
        pc.wait_for_timeout(1500)
        dis, why = run_btn(pc)
        check("1-2 [화면 잠금] PC 미션 실행 버튼 잠김", dis and "무적재 이동 중" in why, why)
        shot(pc, "1_nav_first_pc"); shot(ph, "1_nav_first_phone")
        r = p.run(mid)
        check("1-3 [A 거절] 물류 실행 HTTP 200 outcome=rejected reason=owner_busy",
              r.status_code == 200 and r.json().get("outcome") == "rejected" and r.json().get("reason") == "owner_busy", r.text)
        check("1-4 거절 뒤 run_authorized false, 자동 재실행 없음", not p.state()["a_state"]["run_authorized"])
        # 화면 버튼 강제 클릭(우회) — 클릭 이벤트를 직접 보내도 서버가 거절, 메시지는 '거부 (A)'
        pc.evaluate("document.querySelector('#run-btn').disabled=false; document.querySelector('#run-btn').click()")
        pc.wait_for_timeout(1500)
        toast = pc.evaluate("document.body.innerText")
        check("1-5 PC: 강제 클릭도 'A 거절'로 표시, 다시 잠김", "미션 실행 거부 (A)" in toast and run_btn(pc)[0])
        shot(pc, "1_nav_first_pc_forced")
        # 취소 처리 중·취소 후 잠금
        r = note("무적재 취소", p.e.post(f"/api/nav/commands/{cid(0x101)}/cancel"))
        check("1-6 무적재 취소 200", r.status_code == 200, r.text[:120])
        p.wait(lambda: p.e.get(f"/api/nav/commands/{cid(0x101)}").json().get("state") == "CANCELED", "CANCELED")
        p.wait(lambda: p.state()["nav"]["lock"] is not None, "취소 후 잠금")
        pc.wait_for_timeout(1500)
        dis, why = run_btn(pc)
        check("1-7 [화면 잠금] 취소 뒤 A 확인 전 PC 실행 잠김", dis and "재승인 대기" in why, why)
        r = p.run(mid, "취소 뒤 물류 실행 (직접 API)")
        check("1-8 [A 거절] 취소 뒤에도 A 가 owner_busy 로 거절", r.json().get("reason") == "owner_busy", r.text)
        r = p.nav(cid(0x102), label="취소 뒤 새 무적재 (직접 API)")
        check("1-9 [A 거절] 취소 뒤 새 무적재도 409 not_ready", r.status_code == 409 and r.json()["reason"] == "not_ready", r.text)
        shot(pc, "1_after_cancel_pc"); shot(ph, "1_after_cancel_phone")
    finally:
        p.close()


def case_logistics_first(br):
    p = Pair("arrive")
    try:
        mid = p.order()
        r = p.run(mid, "물류 실행 (PC 버튼과 같은 API)")
        check("2-1 물류 실행 accepted", r.json().get("outcome") == "accepted", r.text)
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        pc = br.new_page(viewport=PC); pc.goto(p.url("/navigate"))
        p.wait(lambda: p.ctx()["blocked_reason"] == "owner_busy", "owner_busy")
        ph.wait_for_timeout(2000)
        go = [b for b in nav_buttons(ph) if "이동" in b["t"] and "취소" not in b["t"]]
        check("2-2 [화면 잠금] 모바일 780×360 이동 버튼 잠김", go and all(b["d"] for b in go), json.dumps(go, ensure_ascii=False))
        check("2-3 화면 문구에 물류 점유 안내", "물류 운행 중" in ph.evaluate("document.body.innerText"))
        shot(ph, "2_logistics_first_phone"); shot(pc, "2_logistics_first_pc")
        r = p.nav(cid(0x201))
        check("2-4 [A 거절] 무적재 직접 요청 409 owner_busy", r.status_code == 409 and r.json().get("reason") == "owner_busy", r.text)
        hist = p.e.get("/api/nav/history").json()
        check("2-5 거절은 E 기록에 409 로 남고 재송신 없음",
              [h for h in hist if h["command_id"] == cid(0x201)][0]["http_status"] == 409 and p.ctx()["active_command_id"] is None)
        # 인계 대기 중 잠금
        p.wait(lambda: p.state()["a_state"]["waiting_confirmation"], "인계 대기", 60)
        r = p.nav(cid(0x202), label="인계 대기 중 무적재 (직접 API)")
        check("2-6 [A 거절] 인계 대기 중 409 owner_busy", r.status_code == 409 and r.json()["reason"] == "owner_busy", r.text)
        shot(ph, "2_handoff_wait_phone")
        # 인계 반복 → HOME 복귀
        home_checked = False
        end = time.monotonic() + 120
        while time.monotonic() < end:
            a = p.state()["a_state"]
            if a["mission_status"] == "completed":
                break
            if a["waiting_confirmation"] and a.get("current_goal"):
                note("인계 확인", p.e.post("/api/handoffs", json={"mission_id": mid, "step_id": a["current_goal"]["step_id"]}))
            if a["mission_status"] == "returning_home" and not home_checked:
                r = p.nav(cid(0x203), label="HOME 복귀 중 무적재 (직접 API)")
                check("2-7 [A 거절] HOME 복귀 중 409 owner_busy", r.status_code == 409 and r.json()["reason"] == "owner_busy", r.text)
                shot(ph, "2_returning_home_phone")
                home_checked = True
            time.sleep(.5)
        check("2-8 물류 정상 완료", p.state()["a_state"]["mission_status"] == "completed")
        if not home_checked:
            check("2-7 HOME 복귀 구간 관측", False, "returning_home 상태를 보지 못함")
        p.wait(lambda: p.ctx()["blocked_reason"] is None, "점유 해제")
        r = p.nav(cid(0x204), label="물류 완료 뒤 새 무적재")
        check("2-9 완료 뒤 새 무적재 200", r.status_code == 200, r.text)
        p.wait(lambda: p.e.get(f"/api/nav/commands/{cid(0x204)}").json().get("state") == "ARRIVED", "ARRIVED", 20)
        check("2-10 새 무적재 ARRIVED", True)
        shot(ph, "2_after_complete_phone")
    finally:
        p.close()


def case_simultaneous(br):
    # (a) 두 화면 동시 클릭  (b) API 동시 요청 3회
    p = Pair("arrive")
    try:
        mid = p.order()
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        pc.wait_for_timeout(2000); ph.wait_for_timeout(1000)
        # 모바일 S1 선택 후 두 버튼을 같은 순간에 누른다
        ph.locator("text=S1").first.click()
        ph.wait_for_timeout(300)
        go = ph.locator("button", has_text="이동").first
        pc.evaluate("window.__go = () => document.querySelector('#run-btn').click()")
        pc.evaluate("setTimeout(window.__go, 300)")      # PC 실행 버튼과 모바일 이동 버튼을 거의 같은 순간에
        try:
            go.click(timeout=3000)
        except Exception:
            pass   # PC 실행을 서버 알림으로 먼저 받아 이동 버튼이 잠긴 경우 (휴대폰이 진 것)
        pc.wait_for_timeout(2500); ph.wait_for_timeout(500)
        st, cx = p.state(), p.ctx()
        nav_won = cx["active_command_id"] is not None or any(h["state"] in ("ARRIVED",) for h in p.e.get("/api/nav/history").json())
        log_won = st["a_state"]["run_authorized"]
        check("3-1 두 화면 동시 요청: 하나만 시작", nav_won != log_won, f"nav={nav_won} logistics={log_won}")
        shot(pc, "3_simultaneous_pc"); shot(ph, "3_simultaneous_phone")
    finally:
        p.close()
    wins = []
    for i in range(3):
        p = Pair("hold")
        try:
            mid = p.order()
            bar = Barrier(2)

            def go_run():
                bar.wait(5)
                return p.run(mid, f"동시#{i} 물류")

            with ThreadPoolExecutor(1) as pool:
                fr = pool.submit(go_run)
                bar.wait(5)
                rn = p.nav(cid(0x300 + i), label=f"동시#{i} 무적재")
                rr = fr.result()
            nav_ok = rn.status_code == 200
            log_ok = rr.json().get("outcome") == "accepted"
            loser = rr.json() if nav_ok else rn.json()
            wins.append("무적재" if nav_ok else "물류")
            check(f"3-2.{i} API 동시 요청: 정확히 하나만 수락, 다른 쪽 owner_busy",
                  nav_ok != log_ok and loser.get("reason") == "owner_busy", f"승자={wins[-1]} 패자={loser}")
        finally:
            p.close()
    LOG.append({"step": "API 동시 요청 승자", "status": None, "body": wins})


def case_restart_review(br):
    p = Pair("hold")
    try:
        mid = p.order()
        p.nav(cid(0x401))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "잠금")
        p.stop_a()
        time.sleep(1.5)
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        ph.wait_for_timeout(2500)
        dis, why = run_btn(pc)
        check("4-1 A 중단 중 PC 실행 잠김 (확인 불가)", dis, why)
        shot(ph, "4_a_down_phone")
        p.start_a()
        p.wait(lambda: p.e.get(f"/api/nav/commands/{cid(0x401)}").json().get("state") == "REVIEW", "REVIEW", 20)
        check("4-2 A 재시작 → 같은 ID REVIEW", True)
        p.wait(lambda: p.state()["nav"]["lock"] is not None, "잠금 유지")
        pc.wait_for_timeout(2000)
        dis, why = run_btn(pc)
        check("4-3 [화면 잠금] REVIEW 중 PC 실행 잠김", dis, why)
        mid = p.order()                                  # A MOCK 물류는 메모리라 재시작하면 미션이 새로 생김
        r = p.run(mid, "REVIEW 중 물류 실행 (직접 API)")
        check("4-4 [A 거절] REVIEW 중 물류 owner_busy", r.json().get("reason") == "owner_busy", r.text)
        r = p.nav(cid(0x402), label="REVIEW 중 새 무적재 (직접 API)")
        check("4-5 [A 거절] REVIEW 중 새 무적재 409", r.status_code == 409, r.text)
        shot(ph, "4_review_phone"); shot(pc, "4_review_pc")
    finally:
        p.close()


def case_lost(br):
    p = Pair("hold")
    try:
        mid = p.order()
        p.stop_a()
        r = p.nav(cid(0x501), label="A 응답 없음 중 무적재")
        check("5-1 응답 없음 → E 503 (결과 모름)", r.status_code == 503, r.text)
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_unconfirmed", "불확실 잠금")
        pc.wait_for_timeout(1500)
        dis, why = run_btn(pc)
        check("5-2 [화면 잠금] 결과 모름 동안 PC 실행 잠김", dis and "결과 확인 중" in why, why)
        p.start_a()
        p.wait(lambda: p.e.get(f"/api/nav/commands/{cid(0x501)}").status_code == 404, "404", 15)
        time.sleep(3)
        hist = [h for h in p.e.get("/api/nav/history").json() if h["command_id"] == cid(0x501)][0]
        check("5-3 A 재기동 뒤 원래 ID 조회 → 404, 재송신 없음 (A 활성 명령 없음)",
              p.ctx()["active_command_id"] is None and hist["attempts"] == 1, json.dumps(hist, ensure_ascii=False)[:200])
        check("5-4 404 만으로 잠금 해제 안 함", p.state()["nav"]["lock"] == "nav_unconfirmed")
        ph.wait_for_timeout(2000)
        body = ph.evaluate("document.body.innerText")
        check("5-5 모바일: 같은 번호 이어서 조회·잠금, 재송신 버튼 없음, 관제 안내",
              not ph.locator("#resend").is_visible() and "찾지 못했어요" in body and "관제" in body and ph.locator("#go").is_disabled())
        shot(ph, "5_lost_404_phone"); shot(pc, "5_lost_404_pc")
    finally:
        p.close()


if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        for case in (case_nav_first, case_logistics_first, case_simultaneous, case_restart_review, case_lost):
            try:
                case(br)
            except Exception as exc:  # 한 사례 실패가 나머지를 막지 않게
                check(f"{case.__name__} 실행", False, repr(exc))
        br.close()
    (SHOTS / "responses.json").write_text(json.dumps(LOG, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [r for r in RESULTS if not r[1]]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} PASS  (MOCK — 실차·ROS·Nav2·SIM 미확인)")
    sys.exit(1 if bad else 0)
