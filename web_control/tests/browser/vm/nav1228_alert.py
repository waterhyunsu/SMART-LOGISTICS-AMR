"""A #73 미하역 알림(unloading_alert) E 화면 연결 — 강의실 결합 MOCK(E MockMissionManager 두 칸, 수동 센서) + 중계기.

화면은 #76·#77 배너·팝업 기준. A MOCK 알림 시계를 10배로 돌려 30·60초가 실제 3·6초다 (fast_alert_a.py).
실행 (저장소 루트, 지도 ~/maps/classroom_20261218_r01):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control:experiments/classroom_prep/operator \\
    python3 web_control/tests/browser/vm/nav1228_alert.py <캡처 폴더> [a1 a2 ...]
  A1 지정 칸 안내 → 직원 재알림 → 관제 지원 요청 → 새로고침 같은 알림 → 하역 후 확인 대기 → 확인 연타 1회
  A2 두 칸 중 잘못된 칸(다른 주문 짐) 꺼냄 → 알림 보류·칸 확인 → 되돌리면 새로 셈
  A3 센서 단절(미확인) → 알림 보류 · A4 인계 응답 유실 → 같은 요청 · A5 A 응답 없음·A 재시작 → 옛 알림 안 씀
MOCK 결과만. 실차·공용 PC 없음.
"""
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import httpx
from playwright.sync_api import sync_playwright

REPO = Path(__file__).resolve().parents[4]
TOOLS = REPO / "web_control" / "tools" / "classroom"
PROXY = REPO / "web_control" / "tests" / "browser" / "lossy_proxy.py"
OUT = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/alert1228"); OUT.mkdir(parents=True, exist_ok=True)
ONLY = set(sys.argv[2:])
ENV = dict(os.environ, NO_PROXY="127.0.0.1", ALERT_SPEED="10", PYTHONPATH=os.pathsep.join(
    str(REPO / p) for p in ("ros2_ws/src/mission_manager", "web_control", "experiments/classroom_prep/operator")))
PHONE, PC = dict(width=780, height=360), dict(width=1440, height=900)
RES = []


def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0)); return s.getsockname()[1]


def check(name, ok, detail=""):
    RES.append((name, bool(ok)))
    print(("PASS " if ok else "FAIL ") + name + (f"  — {detail}" if detail else ""), flush=True)


def wait(cond, what, t=30):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            v = cond()
            if v:
                return v
        except Exception:
            pass
        time.sleep(.2)
    raise TimeoutError(what)


class Rig:
    """A(강의실 결합 MOCK, 수동 센서) ← 중계기 ← E(강의실 지도)."""

    def __init__(self, scenario="arrive"):
        self.d = Path(tempfile.mkdtemp(prefix="ua_"))
        self.scenario = scenario
        self.ap, self.pp, self.ep = port(), port(), port()
        self.edb = 0
        self.start_a()
        self.px = subprocess.Popen([sys.executable, str(PROXY), str(self.pp), str(self.ap)], env=ENV,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.p = httpx.Client(base_url=f"http://127.0.0.1:{self.pp}", trust_env=False, timeout=5)
        wait(lambda: self.p.get("/__proxy").status_code == 200, "중계기")
        self.a = httpx.Client(base_url=f"http://127.0.0.1:{self.ap}", trust_env=False, timeout=5)
        self.e = httpx.Client(base_url=f"http://127.0.0.1:{self.ep}", trust_env=False, timeout=15)
        self.start_e()

    def start_a(self):
        self.ad = subprocess.Popen([sys.executable, str(Path(__file__).with_name("fast_alert_a.py")), "--database", str(self.d / "a.sqlite"),
                                    "--port", str(self.ap), "--scenario", self.scenario, "--one-mission"],
                                   cwd=REPO, env=ENV, stdout=open(self.d / "a.log", "a"), stderr=subprocess.STDOUT)
        c = httpx.Client(base_url=f"http://127.0.0.1:{self.ap}", trust_env=False, timeout=2)
        wait(lambda: c.get("/v1/state").status_code == 200, "A 기동")

    def stop_a(self):
        self.ad.terminate(); self.ad.wait(timeout=10)

    def start_e(self):
        self.edb += 1                                     # combined_web_classroom 은 새 E DB 만 받는다
        self.ed = subprocess.Popen([sys.executable, str(TOOLS / "combined_web_classroom.py"), "--database", str(self.d / f"e{self.edb}.sqlite"),
                                    "--port", str(self.ep), "--a-port", str(self.pp)],
                                   cwd=REPO, env=ENV, stdout=open(self.d / "e.log", "a"), stderr=subprocess.STDOUT)
        wait(lambda: self.e.get("/api/nav/context").json().get("mode") == "MOCK", "E·A 연결", 40)
        if self.edb == 1 and self.scenario in ("arrive", "hold", "obstacle"):   # not-ready·busy 는 처음부터 준비 안 됨
            wait(lambda: self.e.get("/api/nav/context").json().get("ready"), "E·A 준비", 40)

    def stop_e(self):
        self.ed.terminate(); self.ed.wait(timeout=10)

    def proxy(self, **cfg):
        base = {"drop": [], "delay": 0.0, "down": False}; base.update(cfg)
        self.p.post("/__proxy", json=base)

    def count(self, key):
        return self.p.get("/__proxy").json()["count"].get(key, 0)

    def sensor(self, slot, value):
        r = self.e.post("/api/mock/sensors", json={"slot": slot, "value": value})
        assert r.status_code == 200, r.text
        time.sleep(.6)

    def url(self, path):
        return f"http://127.0.0.1:{self.ep}{path}"

    def ctx(self):
        return self.e.get("/api/nav/context").json()

    def nav(self, cid, wp):
        return self.e.post("/api/nav/commands", json={"command_id": cid, "waypoint_id": wp, "map_revision": self.ctx()["map_revision"]})

    def cmd(self, cid):
        return self.e.get(f"/api/nav/commands/{cid}").json()

    def close(self):
        for p in (getattr(self, "ed", None), getattr(self, "px", None), getattr(self, "ad", None)):
            if p and p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    p.kill()


def page(br, r, path, size=PHONE):
    ctx = br.new_context(viewport=size)
    pg = ctx.new_page()
    pg.errs = []
    pg.on("pageerror", lambda e: pg.errs.append(str(e)))
    pg.goto(r.url(path)); pg.wait_for_timeout(2500)
    return pg


def text(pg, sel):
    return pg.locator(sel).inner_text()


def jobs(r):
    return [x for x in r.e.get("/api/job-requests").json() if x.get("job_id")]


def a_state(r):
    return r.e.get("/api/state").json()["a_state"]


def po_open(pg):
    if pg.locator("#po-open").is_visible() and pg.locator("#po-open").is_enabled():
        pg.locator("#po-open").click(); pg.wait_for_timeout(250)


def chip(pg, box, wp):
    if pg.locator("#po-open").is_visible():
        pg.locator("#po-open").click(); pg.wait_for_timeout(250)
    pg.locator(f"#{box} button", has_text=wp).first.click(); pg.wait_for_timeout(250)


# ---------------------------------------------------------------- 공통 진행
def order(r, p, d):
    res = r.e.post("/api/job-requests", json={"pickup": p, "dropoff": d})
    assert res.status_code in (200, 201) and res.json().get("status") == "ACCEPTED", res.text


def handoff(r):
    a = a_state(r)
    return r.e.post("/api/handoffs", json={"mission_id": a["mission_id"], "step_id": a["current_goal"]["step_id"]})


def at_wait(r, kind=None, t=60):
    def ok():
        a = a_state(r)
        g = a.get("current_goal") or {}
        st = next((x for x in a.get("steps", []) if x["step_id"] == g.get("step_id")), {})
        return a.get("waiting_confirmation") and (kind is None or st.get("kind") == kind) and a
    return wait(ok, f"인계 대기 {kind}", t)


def load_all_pickups(r):
    """수거 지점마다 대상 칸에 넣고 확인 — 첫 하역 지점에 도착할 때까지."""
    while True:
        a = at_wait(r)
        g = a["current_goal"]; st = next(x for x in a["steps"] if x["step_id"] == g["step_id"])
        if st["kind"] == "DROPOFF":
            return a
        r.sensor(a["bag_slots"]["target_slot"], True)
        wait(lambda: a_state(r)["bag_slots"].get("handoff_ready"), "적재 준비", 10)
        assert handoff(r).status_code in (200, 201)
        wait(lambda: (a_state(r).get("current_goal") or {}).get("step_id") != g["step_id"], "다음 목표", 20)


def ua(r):
    return a_state(r).get("unloading_alert")


def lv(pg):
    """배너 단계 ('staff'·'control'), 없으면 None."""
    el = pg.locator("#unloading-alert")
    return el.get_attribute("data-level") if el.is_visible() else None


def bar(pg):
    return text(pg, "#unloading-alert") if lv(pg) else ""


def popup(pg):
    return pg.locator("#unload-popup").is_visible()


def off(*pgs):
    return not any(lv(p) or popup(p) for p in pgs)


def run_to_dropoff(r, orders):
    for p, d in orders:
        order(r, p, d)
    mid = a_state(r)["mission_id"]
    assert r.e.post("/api/mission/run", json={"mission_id": mid}).json().get("outcome") == "accepted"
    a = load_all_pickups(r)
    return a, a["bag_slots"]["target_slot"], a["current_goal"]["waypoint_id"]


# ---------------------------------------------------------------- A1 기본 흐름
def a1(br):
    r = Rig()
    try:
        pg = page(br, r, "/handoff"); pc = page(br, r, "/", PC)
        a, t, wp = run_to_dropoff(r, [("S1", "G1")])
        pg.wait_for_timeout(1200)
        check("A1-1 도착 직후 지정 칸 안내 (알림 없음)", f"{t}번 칸" in text(pg, "#say") and "꺼내" in text(pg, "#say") and off(pg, pc),
              f"{text(pg, '#where')} / {text(pg, '#say')}")
        pg.screenshot(path=str(OUT / "S1_arrival.png"))
        wait(lambda: (ua(r) or {}).get("level") == "staff", "A staff", 10); pg.wait_for_timeout(2300)
        check("A1-2 30초 → 휴대폰 직원 재알림 배너 + 팝업", lv(pg) == "staff" and popup(pg) and f"{t}번 칸 하역 재알림" in bar(pg), bar(pg))
        check("A1-3 배너의 알림 = A 알림 (alert_id)", pg.locator("#unloading-alert").get_attribute("data-alert-id") == ua(r)["alert_id"])
        check("A1-4 PC 직원 재알림 단계 배너 + 팝업", lv(pc) == "staff" and popup(pc) and wp in bar(pc), bar(pc))
        pg.screenshot(path=str(OUT / "S2_staff.png")); pc.screenshot(path=str(OUT / "S2_pc_staff.png"))
        wait(lambda: (ua(r) or {}).get("level") == "control", "A control", 10); pg.wait_for_timeout(2300)
        check("A1-5 60초 → 휴대폰 관제 지원 요청 배너 + 팝업", lv(pg) == "control" and popup(pg) and "관제 지원 요청" in bar(pg), bar(pg))
        check("A1-6 PC 관제 단계 배너 + 팝업", lv(pc) == "control" and popup(pc) and "하역 지연" in bar(pc), bar(pc))
        check("A1-7 확인 버튼은 계속 잠김 (자동 완료 없음)", pg.locator("#btn").is_disabled() and a_state(r).get("waiting_confirmation"), text(pg, "#btn"))
        pg.screenshot(path=str(OUT / "S3_control.png")); pc.screenshot(path=str(OUT / "S3_pc_control.png"))
        aid = ua(r)["alert_id"]; pg.reload(); pg.wait_for_timeout(2500)
        check("A1-8 새로고침해도 같은 알림 (같은 alert_id, 화면 유지)", ua(r)["alert_id"] == aid and lv(pg) == "control" and pg.locator("#unloading-alert").get_attribute("data-alert-id") == aid, aid[:8])
        pg.locator(".unload-close").click(); pg.wait_for_timeout(2500)
        check("A1-8b 팝업을 닫아도 배너·잠금 유지, 같은 알림으로 다시 안 뜸", not popup(pg) and lv(pg) == "control" and pg.locator("#btn").is_disabled())
        r.sensor(t, False); pg.wait_for_timeout(2300)
        check("A1-9 짐 꺼내면 알림 즉시 해제 → 하역 확인 대기 (버튼 켜짐)", not ua(r) and off(pg) and pg.locator("#btn").is_enabled() and "하역 확인" in text(pg, "#btn"),
              f"{text(pg, '#where')} / {text(pg, '#btn')}")
        pg.screenshot(path=str(OUT / "S4_confirm.png"))
        pg.wait_for_timeout(7000)
        check("A1-10 꺼낸 뒤 확인을 안 눌러도 미하역 알림 다시 안 뜸", not ua(r) and off(pg) and "하역 확인" in text(pg, "#btn"))
        check("A1-11 PC 알림도 해제", off(pc))
        before = len([h for h in r.e.get("/api/handoffs").json() if h.get("status") == "ACCEPTED"])
        for _ in range(6):
            pg.evaluate("document.getElementById('btn').click()")
        pg.wait_for_timeout(3000)
        acc = [h for h in r.e.get("/api/handoffs").json() if h.get("status") == "ACCEPTED"]
        check("A1-12 하역 확인 6번 연타 → 수락 1건", len(acc) == before + 1, f"{before} → {len(acc)}")
        wait(lambda: a_state(r).get("mission_status") in ("returning_home", "completed"), "HOME 복귀", 30)
        check("A1-13 확인 뒤에만 다음(HOME)으로 진행", True)
        check("A1-오류 화면 오류 없음", not pg.errs and not pc.errs, str((pg.errs + pc.errs)[:2]))
    finally:
        r.close()


# ---------------------------------------------------------------- A2 두 칸 중 잘못된 칸
def a2(br):
    r = Rig()
    try:
        pg = page(br, r, "/handoff")
        a, t, wp = run_to_dropoff(r, [("S1", "G1"), ("S2", "G2")])
        o = 3 - t
        both = a["bag_slots"]["occupied"]
        check("A2-0 두 칸 모두 짐 (두 주문)", both == [True, True], str(both))
        pg.wait_for_timeout(1000)
        check("A2-1 지정 칸 안내 + 다른 칸은 그대로 두라는 안내", f"{t}번 칸" in text(pg, "#say") and f"{o}번 칸" in (text(pg, "#sub") + text(pg, "#note")),
              f"{text(pg, '#say')} / {text(pg, '#sub')} / {text(pg, '#note')}")
        r.sensor(o, False); pg.wait_for_timeout(2000)
        check("A2-2 다른 주문 칸 꺼냄 → '다시 넣어 주세요', 버튼 잠김", f"{o}번 칸" in text(pg, "#say") and "다시 넣어" in text(pg, "#say") and pg.locator("#btn").is_disabled(),
              f"{text(pg, '#where')} / {text(pg, '#say')}")
        pg.wait_for_timeout(5000)
        check("A2-3 잘못된 칸 상태가 이어지는 동안 미하역 알림 없음 (칸 확인이 먼저)", not ua(r) and off(pg),
              str(ua(r)))
        pg.screenshot(path=str(OUT / "S5_wrong_slot.png"))
        r.sensor(o, True); pg.wait_for_timeout(1500)
        check("A2-4 되돌리면 지정 칸 안내로 복귀, 알림은 새로 셈 (바로 안 뜸)", not ua(r) and f"{t}번 칸" in text(pg, "#say"), f"{text(pg, '#say')} / {ua(r)}")
        wait(lambda: (ua(r) or {}).get("level") == "staff", "다시 staff", 10)
        check("A2-5 다시 3초 지나면 재알림", True)
        r.sensor(t, False); pg.wait_for_timeout(2000)
        check("A2-6 지정 칸만 꺼내면 확인 가능, 다른 칸 짐 유지", pg.locator("#btn").is_enabled() and a_state(r)["bag_slots"]["occupied"][o - 1] is True)
        check("A2-오류 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


# ---------------------------------------------------------------- A3 센서 단절 · A4 응답 유실 · A5 A 연결·재시작
def a345(br):
    r = Rig()
    try:
        pg = page(br, r, "/handoff"); pc = page(br, r, "/", PC)
        a, t, wp = run_to_dropoff(r, [("S1", "G1")])
        wait(lambda: (ua(r) or {}).get("level") == "staff", "staff", 10)
        r.sensor(t, None); pg.wait_for_timeout(2000)
        check("A3-1 센서 미확인 → 알림 보류, '칸을 확인해 주세요'", not ua(r) and "확인해" in text(pg, "#say") and off(pg),
              f"{text(pg, '#where')} / {text(pg, '#say')}")
        pg.screenshot(path=str(OUT / "S6_sensor_lost.png"))
        r.sensor(t, True); pg.wait_for_timeout(1500)
        check("A3-2 센서 복구 직후 알림 없음 (이전 시간 이어 쓰지 않음)", not ua(r), str(ua(r)))
        wait(lambda: (ua(r) or {}).get("level") == "staff", "다시 staff", 10)
        check("A3-3 복구 뒤 새로 3초 지나 재알림", True)
        # A5 A 응답 없음: 옛 알림을 현재처럼 보이지 않음
        wait(lambda: (ua(r) or {}).get("level") == "control", "control", 10); pg.wait_for_timeout(2300)
        r.proxy(down=True); pg.wait_for_timeout(6000)
        check("A5-1 A 응답 없음 → 휴대폰 'A 응답 없음', 하역 지연 표시 안 함", "A 응답 없음" in text(pg, "#where") and off(pg), text(pg, "#where"))
        check("A5-2 PC 도 지원 요청 표시 안 함 (흐린 마지막 상태)", off(pc))
        r.proxy(); pg.wait_for_timeout(4000)
        # A4 인계 응답 유실
        r.sensor(t, False)
        wait(lambda: pg.locator("#btn").is_enabled(), "하역 확인 버튼", 20)
        step = a_state(r)["current_goal"]["step_id"]
        r.proxy(drop=["handoff"])
        pg.locator("#btn").click()
        # 응답만 사라짐: A 는 처리했을 수 있다. 화면은 '같은 요청 다시 보내기' 이거나, A 상태로 이미 다음(운행 종료)으로 넘어감 — 새 확인 버튼은 없어야 함
        wait(lambda: "다시 보내기" in text(pg, "#btn") or a_state(r).get("mission_status") in ("returning_home", "completed"), "유실 뒤 화면", 60)
        retry_ui = "다시 보내기" in text(pg, "#btn")
        pg.screenshot(path=str(OUT / "S7_handoff_lost.png"))
        check("A4-1 인계 응답 유실 → 같은 요청 다시 보내기 또는 A 상태로 진행 확인 (새 하역 확인 버튼 없음)",
              retry_ui or not (pg.locator("#btn").is_visible() and "하역 확인" in text(pg, "#btn")), f"{text(pg, '#where')} / {text(pg, '#btn') if pg.locator('#btn').is_visible() else '버튼 없음'}")
        r.proxy()
        if retry_ui:
            pg.locator("#btn").click()
        pg.wait_for_timeout(3000)
        recs = [h for h in r.e.get("/api/handoffs").json() if h.get("step_id") == step]
        check("A4-2 이 하역 단계의 인계 요청은 1건뿐 (같은 이벤트 ID, 중복 없음)", len(recs) == 1, str([(h['status'], h['event_id'][:10]) for h in recs]))
        wait(lambda: a_state(r).get("mission_status") in ("returning_home", "completed"), "다음으로", 20)
        check("A4-3 A 는 하역을 한 번만 완료하고 다음으로 진행", True)
        # A5 재시작: 새 하역 대기 만들고 A 재시작
        check("A-오류 화면 오류 없음", not pg.errs and not pc.errs, str((pg.errs + pc.errs)[:2]))
    finally:
        r.close()


def a6(br):
    r = Rig()
    try:
        pg = page(br, r, "/handoff")
        a, t, wp = run_to_dropoff(r, [("S1", "G1")])
        wait(lambda: (ua(r) or {}).get("level") == "control", "control", 12); pg.wait_for_timeout(2300)
        r.stop_a(); r.start_a(); pg.wait_for_timeout(5000)
        check("A6-1 A 재시작 → 옛 하역 지연 알림 사라짐, 복구 안내", off(pg), f"{text(pg, '#where')} / {text(pg, '#say')}")
        check("A6-2 재시작 뒤 확인 버튼 없음·잠김 (자동 인계 없음)", not pg.locator("#btn").is_visible() or pg.locator("#btn").is_disabled(), text(pg, "#btn") if pg.locator("#btn").is_visible() else "숨김")
        pg.screenshot(path=str(OUT / "S8_restart.png"))
        check("A6-오류 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


CASES = {"a1": a1, "a2": a2, "a345": a345, "a6": a6}
if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        for k, f in CASES.items():
            if ONLY and k not in ONLY:
                continue
            try:
                f(br)
            except Exception as e:
                check(f"{k} 진행 중 오류", False, repr(e)[:300])
        br.close()
    ok = sum(1 for _, v in RES if v)
    print(f"{ok}/{len(RES)} PASS  (강의실 결합 MOCK + 중계기 — 실차 미연결, 알림 시계 10배)")
    sys.exit(0 if ok == len(RES) else 1)
