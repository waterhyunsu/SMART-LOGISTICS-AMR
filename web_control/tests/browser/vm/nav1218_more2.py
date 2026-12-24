"""1218 2차 추가 시나리오 (Y): 인계 순서 조합, 적재함 잠금 경계, 화면 연결, 반복.

E 단독 MOCK(센서 조작 가능, uvicorn RUN_MODE=MOCK NAV_MODE=MOCK) 위주, 일부 A 결합 MOCK.
실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/vm/nav1218_more2.py ~/nav1218_shots/more2 [y1 y5 ...]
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

REPO = Path(__file__).resolve().parents[4]
OP = REPO / "experiments/classroom_prep/operator"
SHOTS = Path(sys.argv[1]); SHOTS.mkdir(parents=True, exist_ok=True)
RES, OBS = [], []
REV = "classroom-example-01"


def navopen(pg):
    """12/21 부터 인계 화면은 '무적재 이동 ›' 버튼을 눌러야 이동 조작이 펼쳐진다 (전엔 저절로). 버튼이 있으면 누르고 펼쳐졌는지."""
    if pg.locator("#navgo").is_visible():
        pg.locator("#navgo").click(); pg.wait_for_timeout(1500)
    return pg.locator("#navframe").is_visible()


def check(n, ok, d=""):
    RES.append((n, bool(ok))); print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if d else ""), flush=True)


def observe(n, d):
    OBS.append((n, d)); print(f"OBS  {n}  — {d}", flush=True)


def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0)); return s.getsockname()[1]


def wait(f, what, t=30):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            if f():
                return True
        except Exception:
            pass
        time.sleep(.25)
    raise TimeoutError(what)


class Solo:
    """E 단독 MOCK (물류·무적재 MOCK 모두 E 안, 센서 조작 가능)."""

    def __init__(self, sensors=True):
        self.d = tempfile.mkdtemp(prefix="y_"); self.port = port()
        env = dict(os.environ, NO_PROXY="127.0.0.1", RUN_MODE="MOCK", NAV_MODE="MOCK", AUTO_SYNC="1", DB_PATH=f"{self.d}/e.sqlite")
        env.pop("PYTHONPATH", None); self.env = env
        self.start()
        self.e.post("/api/nav/mock/ready", json={"ok": True})
        if sensors:
            self.e.post("/api/mock/sensors", json={"enabled": True})

    def start(self):
        self.p = subprocess.Popen([sys.executable, "-m", "uvicorn", "app.main:app", "--port", str(self.port)],
                                  cwd=REPO / "web_control", env=self.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.e = httpx.Client(base_url=f"http://127.0.0.1:{self.port}", trust_env=False, timeout=10)
        wait(lambda: self.e.get("/api/config").status_code == 200, "E 기동")

    def stop(self):
        self.p.terminate(); self.p.wait(10)

    def url(self, path):
        return f"http://127.0.0.1:{self.port}{path}"

    def a(self):
        return self.e.get("/api/state").json()["a_state"]

    def order(self, pu, do):
        r = self.e.post("/api/job-requests", json={"pickup": pu, "dropoff": do})
        return r.json()

    def run(self, mid):
        return self.e.post("/api/mission/run", json={"mission_id": mid}).json()

    def nav(self, cid, wp="S1"):
        return self.e.post("/api/nav/commands", json={"command_id": cid, "waypoint_id": wp, "map_revision": REV})

    def arrive(self, cid, t=10):
        """E 단독 MOCK 무적재는 진행자 도구로 진행: 접수 → 주행 → 도착."""
        wait(lambda: self.e.get(f"/api/nav/commands/{cid}").json().get("state") in ("ACCEPTED", "NAVIGATING"), "접수", t)
        self.e.post("/api/nav/mock/dispatch", json={})
        self.e.post("/api/nav/mock/result", json={"command_id": cid, "outcome": "ARRIVED"})
        wait(lambda: self.e.get(f"/api/nav/commands/{cid}").json().get("state") == "ARRIVED", "도착", t)

    def cancel_done(self, cid):
        """취소 → 정지 확인된 취소 결과 → 다음 이동 준비 승인."""
        self.e.post(f"/api/nav/commands/{cid}/cancel")
        self.e.post("/api/nav/mock/result", json={"command_id": cid, "outcome": "CANCELED"})
        wait(lambda: self.e.get(f"/api/nav/commands/{cid}").json().get("state") == "CANCELED", "취소", 10)
        self.e.post("/api/nav/mock/ready", json={"ok": True})

    def cargo(self):
        return self.e.get("/api/nav/summary").json().get("cargo")

    def close(self):
        if self.p.poll() is None:
            self.p.terminate()
            try:
                self.p.wait(5)
            except subprocess.TimeoutExpired:
                self.p.kill()


def drive(p, mid, t=150, on_wait=None):
    """인계를 끝까지. 인계 대기 순서와 칸 최대 사용을 기록."""
    seq, max_load = [], 0
    end = time.monotonic() + t
    while time.monotonic() < end:
        a = p.a()
        b = a.get("bag_slots") or {}
        max_load = max(max_load, sum(1 for j in (b.get("jobs") or []) if j))
        if a["mission_status"] == "completed":
            return seq, max_load, True
        g = a.get("current_goal")
        if a["waiting_confirmation"] and g:
            st = next(x for x in a["steps"] if x["step_id"] == g["step_id"])
            if not seq or seq[-1][0] != g["step_id"]:
                seq.append((g["step_id"], st["waypoint_id"], st["kind"], st["job_id"]))
                if on_wait:
                    on_wait(a, st)
            p.e.post("/api/handoffs", json={"mission_id": mid, "step_id": g["step_id"]})
            time.sleep(.6)
        time.sleep(.3)
    return seq, max_load, False


def order_ok(seq):
    """같은 지점에서 연달아 하는 인계 중 적재가 하역보다 먼저 나오면 위반. 수거 전 하역도 위반."""
    bad = []
    picked = set()
    for i, (_, wp, kind, job) in enumerate(seq):
        if kind == "DROPOFF" and job not in picked:
            bad.append(f"{job[:8]} 수거 전 하역")
        if kind == "PICKUP":
            picked.add(job)
            nxt = [x for x in seq[i + 1:] if x[1] == wp]
            run = []
            for x in seq[i + 1:]:
                if x[1] != wp:
                    break
                run.append(x)
            if any(x[2] == "DROPOFF" for x in run):
                bad.append(f"{wp}: 적재 뒤 같은 지점 하역")
    return bad


def fmt(seq):
    return " → ".join(f"{wp}:{'적재' if k == 'PICKUP' else '하역'}({j[-4:]})" for _, wp, k, j in seq)


# ------------------------------------------------------------------ 인계 순서 조합
ORDER_CASES = {
    "y1a 사용자 재현 (P1→D1, D1→HOME)": [("PICKUP_1", "DROP_1"), ("DROP_1", "HOME")],
    "y1b 교차 (P1→D1, D1→P1)": [("PICKUP_1", "DROP_1"), ("DROP_1", "PICKUP_1")],
    "y1c 같은 경로 2건 (P1→D1 ×2)": [("PICKUP_1", "DROP_1"), ("PICKUP_1", "DROP_1")],
    "y1d 3건 (P1→D1, D1→HOME, HOME→P1)": [("PICKUP_1", "DROP_1"), ("DROP_1", "HOME"), ("HOME", "PICKUP_1")],
    "y1e HOME 수거 (HOME→D1, D1→P1)": [("HOME", "DROP_1"), ("DROP_1", "PICKUP_1")],
    "y1f 3건 같은 수거 (P1→D1, P1→HOME, P1→D1)": [("PICKUP_1", "DROP_1"), ("PICKUP_1", "HOME"), ("PICKUP_1", "DROP_1")],
}


def y1_orders(br):
    """주문 조합별 인계 순서: 같은 지점 하역 먼저, 수거 전 하역 없음, 칸 2개 초과 없음, 모두 완료."""
    for name, orders in ORDER_CASES.items():
        p = Solo()
        try:
            mid = None
            for pu, do in orders:
                r = p.order(pu, do); mid = r.get("mission_id") or mid
            time.sleep(1.5)
            r = p.run(mid)
            seq, mx, done = drive(p, mid)
            bad = order_ok(seq)
            check(f"Y1 {name}", done and not bad and mx <= 2 and len(seq) == 2 * len(orders),
                  f"{fmt(seq)} | 최대 적재 {mx}칸 | 완료={done} {bad}")
        except Exception as exc:
            check(f"Y1 {name} 실행", False, repr(exc)[:200])
        finally:
            p.close()


def y2_add_midway(br):
    """운행 중(첫 적재 뒤) 같은 지점에서 하역·적재가 생기는 주문 추가."""
    p = Solo()
    try:
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]
        time.sleep(1.5); p.run(mid)
        added = {}

        def on_wait(a, st):
            if not added and st["kind"] == "PICKUP":
                added["r"] = p.order("DROP_1", "HOME")
        seq, mx, done = drive(p, mid, on_wait=on_wait)
        observe("Y2 추가 주문 응답", json.dumps({k: added.get("r", {}).get(k) for k in ("status", "reason")}, ensure_ascii=False))
        bad = order_ok(seq)
        check("Y2 운행 중 주문 추가 → 같은 지점 하역 먼저·모두 완료", done and not bad and len(seq) == 4, f"{fmt(seq)} {bad}")
    finally:
        p.close()


# ------------------------------------------------------------------ 적재함 잠금 경계
def y3_cargo_phases(br):
    """물류 각 단계에서 직접 무적재 요청 응답 (A 판정 우선, A 가 안 막으면 E cargo 거절)."""
    p = Solo()
    try:
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]
        time.sleep(1.5)
        r = p.nav("y3" + "0" * 30)
        check("Y3-1 실행 전(주문만, 짐 없음) 무적재 200 (V2 기준)", r.status_code == 200, r.text[:100])
        p.arrive("y3" + "0" * 30)
        p.nav("y3h" + "0" * 29, "HOME")
        p.arrive("y3h" + "0" * 29)
        p.run(mid)
        seen = {}
        end = time.monotonic() + 120
        k = 0
        while time.monotonic() < end:
            a = p.a()
            if a["mission_status"] == "completed":
                break
            phase = ("인계대기" if a["waiting_confirmation"] else a["mission_status"]) + ("·짐있음" if p.cargo()["loaded"] else "")
            if phase not in seen:
                k += 1
                r = p.nav(f"y3{k:02d}" + "0" * 28)
                seen[phase] = f"{r.status_code} {r.json().get('reason') or r.json().get('state')}"
            if a["waiting_confirmation"] and a.get("current_goal"):
                p.e.post("/api/handoffs", json={"mission_id": mid, "step_id": a["current_goal"]["step_id"]}); time.sleep(.6)
            time.sleep(.3)
        observe("Y3-2 단계별 직접 요청", json.dumps(seen, ensure_ascii=False))
        check("Y3-3 물류 중 모든 단계에서 무적재 거절(409), 접수 0건",
              seen and all(v.startswith("409") for v in seen.values()), json.dumps(seen, ensure_ascii=False))
    finally:
        p.close()


def y4_sensor_flicker(br):
    """완료 뒤 칸 센서 깜빡임(짐 있음↔없음 0.3초 간격) 중 화면·직접 요청이 항상 센서와 맞는지."""
    p = Solo()
    try:
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]; time.sleep(1.5); p.run(mid)
        drive(p, mid)
        p.e.post("/api/mock/sensors", json={"auto": False})
        ph = br.new_page(viewport=dict(width=780, height=360)); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2000)
        wrong = []
        for i in range(8):
            v = i % 2 == 0
            p.e.post("/api/mock/sensors", json={"slot": 2, "value": v})
            time.sleep(1.3)   # 서버 1초 주기 + 여유
            r = p.nav(f"y4{i:02d}" + "0" * 28)
            if v and r.status_code != 409:
                wrong.append(f"#{i} 짐 있는데 {r.status_code}")
            if not v and r.status_code == 200:
                p.cancel_done('y4%02d' % i + '0' * 28); time.sleep(.5)
            if not v and r.status_code != 200:
                wrong.append(f"#{i} 짐 없는데 {r.status_code} {r.text[:60]}")
        check("Y4 센서 8회 변화 — 짐 있을 때 항상 거절, 없을 때 접수", not wrong, str(wrong))
    finally:
        p.close()


def y5_e_restart_cargo(br):
    """짐이 남은 상태에서 E 재시작 직후 — 첫 상태를 받기 전에 무적재가 통과하는 틈이 있는지."""
    p = Solo()
    try:
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]; time.sleep(1.5); p.run(mid)
        drive(p, mid)
        p.e.post("/api/mock/sensors", json={"auto": False}); p.e.post("/api/mock/sensors", json={"slot": 1, "value": True})
        time.sleep(1.5)
        check("Y5-1 재시작 전 cargo loaded", p.cargo()["loaded"], str(p.cargo()))
        observe("Y5-2 E 단독 MOCK 은 재시작하면 물류 MOCK 도 새로 시작", "센서 상태가 E 프로세스 안에 있어 재시작 뒤 틈 시험은 결합 MOCK 에서만 의미 있음")
    finally:
        p.close()
    # 결합 MOCK: A(물류 점유) 유지, E 재시작(새 DB) 직후 즉시 요청
    d = tempfile.mkdtemp(prefix="y5_"); ap, ep = port(), port()
    env = dict(os.environ, NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
    a = subprocess.Popen([sys.executable, str(OP / "combined_mock.py"), "--database", f"{d}/a.sqlite", "--port", str(ap)],
                         cwd=REPO, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)
    E = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
    def start_e(db):
        return subprocess.Popen([sys.executable, str(OP / "combined_web.py"), "--database", f"{d}/{db}", "--port", str(ep), "--a-port", str(ap)],
                                cwd=REPO, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    e = start_e("e1.sqlite")
    try:
        wait(lambda: E.get("/api/config").status_code == 200, "E")
        mid = E.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()["mission_id"]
        time.sleep(1.5); E.post("/api/mission/run", json={"mission_id": mid})
        wait(lambda: E.get("/api/state").json()["a_state"]["waiting_confirmation"], "첫 인계 대기", 40)
        st = E.get("/api/state").json()["a_state"]
        E.post("/api/handoffs", json={"mission_id": mid, "step_id": st["current_goal"]["step_id"]})   # 적재 → 짐 있음
        time.sleep(1.5)
        e.terminate(); e.wait(10); e = start_e("e2.sqlite")
        res = []
        end = time.monotonic() + 8
        i = 0
        while time.monotonic() < end:
            try:
                r = E.post("/api/nav/commands", json={"command_id": f"y5{i:02d}" + "0" * 28, "waypoint_id": "S1", "map_revision": REV})
                res.append(f"{r.status_code}:{r.json().get('reason') or r.json().get('state')}")
                i += 1
            except httpx.HTTPError:
                pass
            time.sleep(.1)
        acc = [x for x in res if x.startswith("200")]
        observe("Y5-3 E 재시작 직후 연속 요청 응답", str(sorted(set(res))))
        check("Y5-4 짐 실은 물류 중 E 재시작 직후에도 무적재 접수 0건", not acc and res, f"{len(res)}회 {sorted(set(res))}")
    finally:
        for x in (e, a):
            x.terminate(); x.wait(10)


def y6_concurrent_cargo(br):
    """완료 뒤 짐 있음 상태에서 다른 ID 10개 동시 → 전부 409 cargo_on_board, A 접수 0."""
    p = Solo()
    try:
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]; time.sleep(1.5); p.run(mid); drive(p, mid)
        p.e.post("/api/mock/sensors", json={"auto": False}); p.e.post("/api/mock/sensors", json={"slot": 1, "value": True}); time.sleep(1.5)
        bar = Barrier(10)

        def go(i):
            bar.wait(5); return p.nav(f"y6{i:02d}" + "0" * 28)
        with ThreadPoolExecutor(10) as pool:
            rs = list(pool.map(go, range(10)))
        codes = sorted({f"{r.status_code}:{r.json().get('reason')}" for r in rs})
        ctx = p.e.get("/api/nav/context").json()
        check("Y6 짐 있음 + 동시 10건 → 전부 409 cargo_on_board, 활성 명령 없음",
              codes == ["409:cargo_on_board"] and ctx["active_command_id"] is None, f"{codes} active={ctx['active_command_id']}")
    finally:
        p.close()


def y7_sensor_disabled(br):
    """센서 미연동(bag_slots 없음): 짐 판단은 주문 단계로만. 적재 뒤 하역 전이면 잠금, 완료 뒤 열림."""
    p = Solo(sensors=False)
    try:
        p.e.post("/api/mock/sensors", json={"enabled": False})
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]; time.sleep(1.5); p.run(mid)
        loaded_seen = []

        def on_wait(a, st):
            time.sleep(1.2); loaded_seen.append((st["kind"], p.cargo()["loaded"]))
        seq, mx, done = drive(p, mid, on_wait=on_wait)
        observe("Y7-1 센서 없이 인계 대기 때 cargo.loaded", str(loaded_seen))
        check("Y7-2 센서 없이: 하역 대기(적재 뒤) 때 짐 있음으로 판단", ("DROPOFF", True) in loaded_seen, str(loaded_seen))
        time.sleep(1.5)
        r = p.nav("y7" + "0" * 30)
        check("Y7-3 센서 없이 완료 뒤 무적재 200", done and r.status_code == 200, f"{r.status_code} {r.text[:100]}")
    finally:
        p.close()


# ------------------------------------------------------------------ 화면 연결
def y8_links(br):
    """인계↔무적재 버튼: 주문 전·실행 전·운행 중·완료·짐 남음·연결 끊김 각각."""
    p = Solo()
    try:
        ho = br.new_page(viewport=dict(width=780, height=360)); ho.goto(p.url("/handoff"))
        nv = br.new_page(viewport=dict(width=780, height=360)); nv.goto(p.url("/navigate"))
        def state():
            ho.wait_for_timeout(1800)
            return (navopen(ho), nv.locator("#tohandoff").is_visible(), not nv.locator("#go").is_disabled())
        rows = {}
        rows["주문 전"] = state()
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]
        rows["실행 전"] = state()
        p.run(mid)
        wait(lambda: p.a()["waiting_confirmation"], "인계 대기", 40)
        rows["적재 대기"] = state()
        p.e.post("/api/handoffs", json={"mission_id": mid, "step_id": p.a()["current_goal"]["step_id"]})
        time.sleep(1); rows["적재 뒤 이동"] = state()
        drive(p, mid)
        rows["완료·칸 빔"] = state()
        p.e.post("/api/mock/sensors", json={"auto": False}); p.e.post("/api/mock/sensors", json={"slot": 2, "value": True})
        rows["완료·짐 남음"] = state()
        p.e.post("/api/mock/sensors", json={"slot": 2, "value": False})
        p.stop(); rows["서버 꺼짐"] = state()
        exp = {"주문 전": (True, False, True), "실행 전": (True, False, True), "적재 대기": (False, True, False),
               "적재 뒤 이동": (False, True, False), "완료·칸 빔": (True, False, True), "완료·짐 남음": (False, True, False),
               "서버 꺼짐": (False, None, False)}
        bad = {k: rows[k] for k in exp if not all(e is None or e == v for e, v in zip(exp[k], rows[k]))}
        observe("Y8 (인계화면 무적재버튼, 무적재화면 인계버튼, 이동가능)", json.dumps(rows, ensure_ascii=False))
        check("Y8 단계별 버튼 표시가 기대와 같음", not bad, json.dumps(bad, ensure_ascii=False))
    finally:
        p.close()


def y9_alternating_soak(br):
    """5회: 무적재 S1 → HOME → 물류(같은 미션은 1회만) / 매 회 here·잠금 확인. 결합 MOCK 대신 단독 MOCK (미션 1개 제약 동일)."""
    p = Solo()
    try:
        ph = br.new_page(viewport=dict(width=780, height=360)); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        problems = []
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]
        for k in range(5):
            for wp in ("S1", "HOME"):
                c = f"y9{k}{wp[0]}".ljust(32, "0")
                r = p.nav(c, wp)
                if r.status_code != 200:
                    problems.append(f"{k}{wp} 접수 {r.status_code} {r.text[:60]}"); continue
                p.arrive(c)
                ph.wait_for_timeout(2600)
                if ph.locator("#here").inner_text() != wp:
                    problems.append(f"{k}{wp} 현재 위치 표시 {ph.locator('#here').inner_text()!r}")
            if k == 2:
                p.run(mid); seq, mx, done = drive(p, mid)
                if not done:
                    problems.append("물류 미완료")
                time.sleep(1.5)
        check("Y9 무적재 10회 + 중간 물류 1회 — 접수·도착·현재 위치 모두 정상", not problems, str(problems))
    finally:
        p.close()


def y10_bad_ids_and_cargo_order(br):
    """입력 오류와 짐 거절의 우선순위: 짐 있을 때 잘못된 입력은 422 (형식 오류가 먼저)."""
    p = Solo()
    try:
        mid = p.order("PICKUP_1", "DROP_1")["mission_id"]; time.sleep(1.5); p.run(mid); drive(p, mid)
        p.e.post("/api/mock/sensors", json={"auto": False}); p.e.post("/api/mock/sensors", json={"slot": 1, "value": True}); time.sleep(1.5)
        out = {}
        for label, body in [("숫자 ID", {"command_id": 1, "waypoint_id": "S1", "map_revision": REV}),
                            ("필드 추가", {"command_id": "y10".ljust(32, "0"), "waypoint_id": "S1", "map_revision": REV, "x": 1}),
                            ("배열 본문", [1])]:
            r = p.e.post("/api/nav/commands", json=body); out[label] = f"{r.status_code} {r.text[:60]}"
        r = p.e.post("/api/nav/commands", json={"command_id": 123, "waypoint_id": "S1", "map_revision": REV})
        observe("Y10 짐 있음 + 잘못된 입력", json.dumps(out, ensure_ascii=False))
        check("Y10 짐 있음 + 형식 오류 → 422 (짐 검사보다 형식 검사 먼저), 500 없음", all(v.startswith("422") for v in out.values()), json.dumps(out, ensure_ascii=False))
    finally:
        p.close()


CASES = [y1_orders, y2_add_midway, y3_cargo_phases, y4_sensor_flicker, y5_e_restart_cargo, y6_concurrent_cargo,
         y7_sensor_disabled, y8_links, y9_alternating_soak, y10_bad_ids_and_cargo_order]

if __name__ == "__main__":
    only = set(sys.argv[2:])
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        for case in CASES:
            if only and case.__name__.split("_")[0] not in only:
                continue
            print(f"# {case.__name__}: {case.__doc__.strip().splitlines()[0]}", flush=True)
            try:
                case(br)
            except Exception as exc:
                check(f"{case.__name__} 실행", False, repr(exc)[:300])
        br.close()
    (SHOTS / "observed.json").write_text(json.dumps(OBS, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [r for r in RES if not r[1]]
    print(f"\n{len(RES) - len(bad)}/{len(RES)} PASS, 관찰 {len(OBS)}건 (MOCK)")
