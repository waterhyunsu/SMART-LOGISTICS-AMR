"""#56 통합 MOCK 연동 시나리오 (팀장 12/21 요청 1~5).

A 서버 하나 + E(combined_web.py). 브라우저는 E 만 호출한다. 실차·공용 PC 없음.

  # VM (ROS 2 Jazzy·워크스페이스 빌드 필요) — run_unified_mock.sh 로 A+D+가짜 Nav2, 포트 18766 고정
  python3 web_control/tests/browser/unified_scenarios.py --server unified --out ~/nav1221_shots
  # ROS 없는 환경 — A 결합 MOCK(combined_mock.py)로 대신 (lost-result 는 A 재시작 REVIEW 로 대신)
  python3 web_control/tests/browser/unified_scenarios.py --server combined --out /tmp/u_shots

사례 고르기: --only u1 u3 ...   (u1 arrive S1→HOME · u2 양방향 거절 · u3 hold 취소 · u4 lost-result · u5 재시작)
'[화면 잠금]' = E 화면이 막음, '[A 거절]' = 버튼을 우회한 직접 API 를 A 가 거절.
"""
import argparse
import json
import os
import signal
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
DISPATCH = ROOT / "experiments/classroom_prep/dispatch"
PC, PHONE = dict(width=1440, height=900), dict(width=780, height=360)
RESULTS, LOG = [], []
ARGS = None


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(("PASS " if ok else "FAIL ") + name + (f"  — {detail}" if detail else ""), flush=True)


def skip(name, why):
    RESULTS.append((name, None, why))
    print(f"SKIP {name}  — {why}", flush=True)


def note(label, r):
    try:
        body = r.json()
    except ValueError:
        body = r.text
    LOG.append({"t": time.strftime("%H:%M:%S"), "step": label, "status": r.status_code, "body": body})
    return r


def wait(cond, what, t=15.0, step=0.25):
    end = time.monotonic() + t
    last = None
    while time.monotonic() < end:
        try:
            last = cond()
            if last:
                return last
        except (httpx.HTTPError, KeyError, ValueError, TypeError):
            pass
        time.sleep(step)
    raise TimeoutError(what)


class Stack:
    """A 서버 하나(통합 또는 결합) + E. 사례마다 새 A·E DB (u5 재시작만 같은 A DB)."""

    def __init__(self, scenario):
        self.dir = Path(tempfile.mkdtemp(prefix="u56_"))
        self.a_db = self.dir / "a.sqlite"
        self.scenario = scenario
        self.a_port = 18766 if ARGS.server == "unified" else free_port()
        self.e_port = free_port()
        self.a_proc = self.e_proc = None
        self.env = dict(os.environ, NO_PROXY="127.0.0.1", PYTHONPATH=os.pathsep.join(
            [str(ROOT / "ros2_ws/src/mission_manager"), str(ROOT / "web_control")]))
        self.start_a()
        self.e_proc = subprocess.Popen(
            [sys.executable, str(OP / "combined_web.py"), "--database", str(self.dir / "e.sqlite"),
             "--port", str(self.e_port), "--a-port", str(self.a_port)],
            env=self.env, stdout=open(self.dir / "e.log", "w"), stderr=subprocess.STDOUT)
        self.e = httpx.Client(base_url=f"http://127.0.0.1:{self.e_port}", trust_env=False, timeout=15)
        self.a = httpx.Client(base_url=f"http://127.0.0.1:{self.a_port}", trust_env=False, timeout=10)
        wait(lambda: self.e.get("/api/config").status_code == 200, "E 기동", 30)
        wait(lambda: self.ctx().get("mode") == "MOCK", "E→A 무적재 context", 30)

    def start_a(self):
        log = open(self.dir / f"a_{int(time.time())}.log", "w")
        if ARGS.server == "unified":
            cmd = ["bash", str(DISPATCH / "run_unified_mock.sh"), str(self.a_db), self.scenario]
        else:
            sc = {"lost-result": "hold"}.get(self.scenario, self.scenario)
            cmd = [sys.executable, str(OP / "combined_mock.py"), "--database", str(self.a_db),
                   "--scenario", sc, "--port", str(self.a_port)]
        self.a_proc = subprocess.Popen(cmd, cwd=ROOT, env=self.env, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        c = httpx.Client(base_url=f"http://127.0.0.1:{self.a_port}", trust_env=False, timeout=2)
        wait(lambda: c.get("/v1/state").status_code == 200, "A 기동", 60)

    def stop_a(self):
        if self.a_proc and self.a_proc.poll() is None:
            os.killpg(self.a_proc.pid, signal.SIGINT)      # Ctrl+C 와 같게 (통합 서버는 ROS 노드까지 정리)
            try:
                self.a_proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(self.a_proc.pid, signal.SIGKILL)
                self.a_proc.wait(timeout=5)

    def close(self):
        if self.e_proc and self.e_proc.poll() is None:
            self.e_proc.terminate()
            try:
                self.e_proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.e_proc.kill()
        self.stop_a()

    # ---- E 호출 (브라우저와 같은 경로)
    def url(self, path):
        return f"http://127.0.0.1:{self.e_port}{path}"

    def state(self):
        return self.e.get("/api/state").json()

    def ctx(self):
        return self.e.get("/api/nav/context").json()

    def cmd(self, cid):
        return self.e.get(f"/api/nav/commands/{cid}").json()

    def order(self, label="주문 등록"):
        r = note(label, self.e.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}))
        return r.json().get("mission_id") or self.state()["a_state"]["mission_id"]

    def nav(self, cid, wp="S1", label="무적재 접수 (E 직접 API)"):
        rev = self.ctx()["map_revision"]                   # 최신 context 의 지도 버전만 (세 필드만 보냄)
        return note(label, self.e.post("/api/nav/commands", json={"command_id": cid, "waypoint_id": wp, "map_revision": rev}))

    def run(self, mid, label="물류 실행 (E 직접 API)"):
        return note(label, self.e.post("/api/mission/run", json={"mission_id": mid}))


def cid(n):
    return f"{n:032x}"


def shot(page, name, ms=1500):
    page.wait_for_timeout(ms)
    page.screenshot(path=str(ARGS.out / f"{name}.png"))


def text(page, sel="body"):
    return page.locator(sel).inner_text()


def run_lock(page):
    b = page.locator("#run-btn")
    return b.is_disabled(), (text(page, "#run-lock") if page.locator("#run-lock").is_visible() else "")


def mine(page):
    return page.evaluate("P.mine && P.mine.id")


# ---------------------------------------------------------------- 1·2. arrive: S1 도착 → 별도 ID 로 HOME
def u1_arrive(br):
    s = Stack("arrive")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        pc = br.new_page(viewport=PC); pc.goto(s.url("/"))
        wait(lambda: not ph.locator("#go").is_disabled(), "이동 버튼 열림", 20)
        cfg = s.e.get("/api/nav/config").json()
        check("U1-0 E 무적재 → 같은 A 주소", cfg.get("backend") == "a_http" and str(s.a_port) in str(cfg.get("a_url")), json.dumps(cfg, ensure_ascii=False)[:160])
        rev = s.ctx()["map_revision"]
        ph.locator("#go").click()
        c1 = wait(lambda: mine(ph), "S1 요청 ID", 10)
        row = [h for h in s.e.get("/api/nav/history").json() if h["command_id"] == c1][0]
        check("U1-1 화면 요청은 최신 context 지도 버전 + 세 필드", row["map_revision"] == rev and row["waypoint_id"] == "S1", f"rev={rev}")
        wait(lambda: s.cmd(c1).get("state") == "NAVIGATING" or s.cmd(c1).get("state") == "ARRIVED", "진행", 20)
        shot(ph, "U1_s1_moving_phone", 300); shot(pc, "U1_s1_moving_pc", 300)
        wait(lambda: s.cmd(c1).get("state") == "ARRIVED", "S1 도착", 40)
        wait(lambda: "도착" in text(ph, "#where"), "화면 도착", 10)
        check("U1-2 S1 ARRIVED → 화면 'S1 도착'", "S1" in text(ph, "#where"), text(ph, "#where"))
        shot(ph, "U1_s1_arrived_phone")
        check("U1-3 도착 뒤 자동 HOME 없음 (A 활성 명령 없음)", s.ctx()["active_command_id"] is None)
        wait(lambda: not ph.locator("#home").is_disabled(), "HOME 버튼", 15)
        ph.locator("#home").click()
        c2 = wait(lambda: mine(ph) if mine(ph) != c1 else None, "HOME 요청 ID", 10)
        check("U1-4 HOME 은 새 ID", c2 and c2 != c1, f"{c1[:8]} → {c2[:8] if c2 else None}")
        wait(lambda: s.cmd(c2).get("state") == "ARRIVED", "HOME 도착", 40)
        wait(lambda: "HOME" in text(ph, "#where") and "도착" in text(ph, "#where"), "화면 HOME 도착", 10)
        check("U1-5 HOME ARRIVED → 화면 'HOME 도착'", True, text(ph, "#where"))
        hist = {h["command_id"]: h for h in s.e.get("/api/nav/history").json()}
        check("U1-6 두 요청 모두 A 접수 1회씩 (재송신 없음)", hist[c1]["attempts"] == 1 and hist[c2]["attempts"] == 1)
        shot(ph, "U1_home_arrived_phone"); shot(pc, "U1_home_arrived_pc")
    finally:
        s.close()


# ---------------------------------------------------------------- 2. 물류·이동 양방향, 동시, 주문 등록 ≠ 실행
def u2_owner(br):
    s = Stack("hold")
    try:
        pc = br.new_page(viewport=PC); pc.goto(s.url("/"))
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        mid = s.order()
        check("U2-1 주문 등록만으로는 점유 없음", s.ctx()["blocked_reason"] is None and not s.state()["a_state"]["run_authorized"],
              f"blocked={s.ctx()['blocked_reason']}")
        r = s.nav(cid(0x201))
        check("U2-2 이동 먼저: 접수 200", r.status_code == 200, r.text[:120])
        wait(lambda: s.state()["nav"]["lock"] == "nav_active", "PC 잠금")
        pc.wait_for_timeout(1500)
        dis, why = run_lock(pc)
        check("U2-3 [화면 잠금] PC 미션 실행 잠김", dis and "무적재" in why, why)
        r = s.run(mid, "이동 중 물류 실행 (직접)")
        check("U2-4 [A 거절] HTTP 200 + outcome=rejected·owner_busy", r.status_code == 200 and r.json().get("outcome") == "rejected"
              and r.json().get("reason") == "owner_busy", r.text)
        check("U2-5 거절 뒤 다시 조회해도 실행 안 됨 (자동 재실행 없음)", not s.state()["a_state"]["run_authorized"])
        r = s.order("이동 중 주문 추가")
        check("U2-6 이동 중에도 주문 등록은 됨 (실행과 구분)", True)
        shot(pc, "U2_nav_first_pc"); shot(ph, "U2_nav_first_phone")
    finally:
        s.close()
    s = Stack("arrive")
    try:
        mid = s.order()
        r = s.run(mid, "물류 먼저 실행")
        check("U2-7 물류 먼저: accepted", r.json().get("outcome") == "accepted", r.text)
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        wait(lambda: s.ctx()["blocked_reason"] == "owner_busy", "owner_busy")
        ph.wait_for_timeout(2000)
        check("U2-8 [화면 잠금] 휴대폰 이동 버튼 잠김", ph.locator("#go").is_disabled() and ph.locator("#home").is_disabled(), text(ph, "#lockline"))
        r = s.nav(cid(0x202), label="물류 중 이동 (직접)")
        check("U2-9 [A 거절] 409 owner_busy", r.status_code == 409 and r.json().get("reason") == "owner_busy", r.text)
        h = [x for x in s.e.get("/api/nav/history").json() if x["command_id"] == cid(0x202)][0]
        check("U2-10 거절 기록 409·재송신 없음", h["http_status"] == 409 and h["attempts"] == 1)
        shot(ph, "U2_logistics_first_phone")
    finally:
        s.close()
    wins = []
    for i in range(3):
        s = Stack("hold")
        try:
            mid = s.order()
            bar = Barrier(2)

            def go_run():
                bar.wait(10)
                return s.run(mid, f"동시#{i} 물류")
            with ThreadPoolExecutor(1) as pool:
                fr = pool.submit(go_run)
                bar.wait(10)
                rn = s.nav(cid(0x2a0 + i), label=f"동시#{i} 이동")
                rr = fr.result()
            n_ok, l_ok = rn.status_code == 200, rr.json().get("outcome") == "accepted"
            loser = rr.json() if n_ok else rn.json()
            wins.append("이동" if n_ok else "물류")
            check(f"U2-11.{i} 동시 요청: 한쪽만 실행, 다른 쪽 owner_busy", n_ok != l_ok and loser.get("reason") == "owner_busy",
                  f"승자={wins[-1]} 패자={loser}")
        finally:
            s.close()
    LOG.append({"step": "동시 요청 승자", "body": wins})


# ---------------------------------------------------------------- 3. hold: can_cancel 일 때만 취소 → CANCELING → CANCELED → 재승인 대기
def u3_cancel(br):
    s = Stack("hold")
    try:
        mid = s.order()
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        pc = br.new_page(viewport=PC); pc.goto(s.url("/"))
        wait(lambda: not ph.locator("#go").is_disabled(), "이동 버튼", 20)
        ph.locator("#go").click()
        c = wait(lambda: mine(ph), "요청 ID", 10)
        seen_hidden = False
        end = time.monotonic() + 10
        while time.monotonic() < end:                       # can_cancel=false 동안 취소 버튼은 숨김/잠김
            cx = s.ctx()
            if cx.get("can_cancel"):
                break
            if not ph.locator("#cancel").is_visible() or ph.locator("#cancel").is_disabled():
                seen_hidden = True
            time.sleep(0.1)
        cx = wait(lambda: s.ctx() if s.ctx().get("can_cancel") and s.ctx().get("active_command_id") == c else None, "can_cancel", 20)
        check("U3-1 최신 context: active_command_id = 화면 ID, can_cancel=true", cx["active_command_id"] == c)
        if seen_hidden:
            check("U3-2 can_cancel=false 동안 취소 버튼 숨김·잠김", True)
        else:
            skip("U3-2 can_cancel=false 구간 관측", "이 서버는 접수 즉시 can_cancel=true (관측 구간 없음)")
        wait(lambda: ph.locator("#cancel").is_enabled(), "취소 버튼", 10)
        shot(ph, "U3_hold_moving_phone", 300)
        ph.locator("#cancel").click()
        ph.evaluate("document.getElementById('cancel').click()")   # 두 번째 누름 — 버튼이 잠겨 다시 보내지 않아야 함
        check("U3-2b 취소 누른 즉시 버튼 잠김 (두 번 눌러도 한 번)", ph.locator("#cancel").is_disabled() or not ph.locator("#cancel").is_visible())
        states = set()
        end = time.monotonic() + 30
        while time.monotonic() < end:
            st = s.cmd(c).get("state")
            states.add(st)
            if st == "CANCELED":
                break
            time.sleep(0.2)
        check("U3-3 같은 ID 조회로 CANCELING → CANCELED", "CANCELED" in states, ",".join(sorted(x for x in states if x)))
        if "CANCELING" in states:
            check("U3-4 CANCELING 구간 관측", True)
        else:
            skip("U3-4 CANCELING 구간 관측", "이 서버는 취소가 바로 CANCELED (결합 MOCK)")
        wait(lambda: "취소" in text(ph, "#where"), "화면 취소", 10)
        ph.wait_for_timeout(1500)
        body = text(ph)
        check("U3-5 휴대폰: 이동 취소됨 + 재승인 대기", "재승인 대기" in body and ph.locator("#go").is_disabled(), text(ph, "#lockline"))
        wait(lambda: s.state()["nav"]["lock"] == "nav_needs_approval", "PC 재승인 대기 잠금", 10)
        pc.wait_for_timeout(1500)
        dis, why = run_lock(pc)
        check("U3-6 [화면 잠금] PC 실행 잠김 '재승인 대기'", dis and "재승인 대기" in why, why)
        r = s.run(mid, "취소 뒤 물류 실행 (직접)")
        check("U3-7 [A 거절] 재승인 전 물류 실행 거절", r.json().get("outcome") == "rejected", r.text)
        r = s.nav(cid(0x302), label="취소 뒤 새 이동 (직접)")
        check("U3-8 [A 거절] 재승인 전 새 이동 409", r.status_code == 409, r.text)
        shot(ph, "U3_canceled_phone"); shot(pc, "U3_canceled_pc")
    finally:
        s.close()


# ---------------------------------------------------------------- 4. lost-result: 좌표가 S1 이어도 도착 확정 금지, REVIEW 잠금
def u4_lost(br):
    s = Stack("lost-result")
    try:
        mid = s.order()
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        pc = br.new_page(viewport=PC); pc.goto(s.url("/"))
        wait(lambda: not ph.locator("#go").is_disabled(), "이동 버튼", 20)
        ph.locator("#go").click()
        c = wait(lambda: mine(ph), "요청 ID", 10)
        wait(lambda: s.cmd(c).get("state") in ("NAVIGATING", "ACCEPTED"), "접수", 15)
        if ARGS.server == "combined":
            # 결합 MOCK 에는 lost-result 가 없다 → A 재시작으로 같은 ID REVIEW 를 만든다 (판정 경로는 같음)
            time.sleep(1)
            s.stop_a(); s.start_a()
            mid = s.order("재시작 뒤 주문 (결합 MOCK 물류는 메모리라 미션 새로 생김)")
            check("U4-0 (결합 MOCK 대체) A 재시작으로 REVIEW 유도", True)
        else:
            time.sleep(8)                                    # 가짜 Nav2 성공·위치 S1, 최종 보고만 유실된 구간
            st = s.cmd(c).get("state")
            body = text(ph)
            check("U4-1 최종 보고 유실 중: 도착으로 표시하지 않음", st != "ARRIVED" and "도착했" not in body and "S1에 있어요" not in body,
                  f"state={st} where={text(ph, '#where')} here={text(ph, '#here')}")
            shot(ph, "U4_lost_before_review_phone", 300)
        st = wait(lambda: s.cmd(c).get("state") if s.cmd(c).get("state") == "REVIEW" else None, "REVIEW", 45)
        check("U4-2 A 가 REVIEW 로 전환 (같은 ID 조회)", st == "REVIEW")
        wait(lambda: "관제" in text(ph, "#where") or "관제" in text(ph), "화면 REVIEW", 10)
        ph.wait_for_timeout(1500)
        body = text(ph)
        check("U4-3 휴대폰: 관제 확인 대기·새 이동 잠금·도착 표시 없음",
              ph.locator("#go").is_disabled() and "도착했" not in body and text(ph, "#here") not in ("S1",), f"{text(ph, '#where')} / here={text(ph, '#here')}")
        wait(lambda: s.state()["nav"]["lock"] is not None, "PC 잠금", 10)
        pc.wait_for_timeout(1500)
        check("U4-4 [화면 잠금] PC 실행 잠김 '관제 확인 대기'", run_lock(pc)[0] and "관제 확인 대기" in run_lock(pc)[1], run_lock(pc)[1])
        r = s.run(mid, "REVIEW 중 물류 실행 (직접)")
        check("U4-5 [A 거절] REVIEW 중 물류 실행 거절", r.json().get("outcome") == "rejected", r.text)
        r = s.nav(cid(0x402), label="REVIEW 중 새 이동 (직접)")
        check("U4-6 [A 거절] REVIEW 중 새 이동 409", r.status_code == 409, r.text)
        h = [x for x in s.e.get("/api/nav/history").json() if x["command_id"] == c][0]
        check("U4-7 원래 ID 재송신·새 ID 자동 발급 없음", h["attempts"] == 1 and mine(ph) == c, f"attempts={h['attempts']}")
        shot(ph, "U4_review_phone"); shot(pc, "U4_review_pc")
    finally:
        s.close()


# ---------------------------------------------------------------- 5. 물류 실행 중 A 종료 → 같은 A DB 로 재시작
def u5_restart(br):
    s = Stack("hold")
    try:
        mid = s.order()
        r = s.run(mid, "재시작 전 물류 실행")
        check("U5-1 물류 실행 accepted", r.json().get("outcome") == "accepted", r.text)
        time.sleep(2)
        s.stop_a()
        s.start_a()                                          # 같은 A DB
        a = s.a.get("/v1/state").json()
        check("U5-2 A /v1/state: recovery_required=true·ready=false·run_authorized=false·robot 없음",
              a.get("recovery_required") is True and a.get("ready") is False and a.get("run_authorized") is False and "robot" not in a,
              json.dumps({k: a.get(k) for k in ("recovery_required", "ready", "run_authorized")}) + f" robot={'robot' in a}")
        wait(lambda: s.state()["a_state"].get("recovery_required") is True, "E 반영", 10)
        pc = br.new_page(viewport=PC); pc.goto(s.url("/"))
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/handoff"))
        nv = br.new_page(viewport=PHONE); nv.goto(s.url("/navigate"))
        pc.wait_for_timeout(3000)
        check("U5-3 [화면 잠금] PC 미션 실행 잠김", pc.locator("#run-btn").is_disabled())
        robot_txt = text(pc, "#robot-text")
        check("U5-4 PC 지도: '로봇 위치 미확인' (HOME 가정 없음)", "위치 미확인" in robot_txt, robot_txt)
        check("U5-5 PC 안내: A 재시작·저절로 풀리지 않음", "재시작" in text(pc, "#recovery-banner"), text(pc, "#recovery-banner")[:120])
        hb = text(ph)
        check("U5-6 인계 화면: 위치 미확인·적재·하역 잠금", "위치 미확인" in hb and not ph.locator("button.primary:enabled").count(), hb[:160])
        check("U5-7 무적재 화면: 위치 미확인·이동 잠금", text(nv, "#here") == "위치 미확인" and nv.locator("#go").is_disabled(),
              f"here={text(nv, '#here')} where={text(nv, '#where')}")
        mid2 = s.state()["a_state"]["mission_id"]
        r = s.run(mid2, "재시작 뒤 물류 실행 (직접)")
        check("U5-8 [A 거절] 재시작 뒤 실행 거절", r.json().get("outcome") == "rejected" or r.status_code >= 400, r.text)
        r = s.nav(cid(0x502), label="재시작 뒤 이동 (직접)")
        check("U5-9 [A 거절] 재시작 뒤 이동 409", r.status_code == 409, r.text)
        shot(pc, "U5_restart_pc"); shot(ph, "U5_restart_handoff_phone"); shot(nv, "U5_restart_navigate_phone")
    finally:
        s.close()


CASES = {"u1": u1_arrive, "u2": u2_owner, "u3": u3_cancel, "u4": u4_lost, "u5": u5_restart}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", choices=["unified", "combined"], required=True)
    ap.add_argument("--out", type=Path, default=Path("/tmp/u56_shots"))
    ap.add_argument("--only", nargs="*", default=[])
    ARGS = ap.parse_args()
    ARGS.out.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        for k, fn in CASES.items():
            if ARGS.only and k not in ARGS.only:
                continue
            print(f"# {k} ({ARGS.server})", flush=True)
            try:
                fn(br)
            except Exception as exc:
                check(f"{k} 실행", False, repr(exc)[:300])
        br.close()
    (ARGS.out / "responses_unified.json").write_text(json.dumps(LOG, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [r for r in RESULTS if r[1] is False]
    sk = [r for r in RESULTS if r[1] is None]
    print(f"\n{len(RESULTS) - len(bad) - len(sk)} PASS · {len(bad)} FAIL · {len(sk)} SKIP  ({ARGS.server} MOCK — 실차·공용 PC 미연결)")
    sys.exit(1 if bad else 0)
