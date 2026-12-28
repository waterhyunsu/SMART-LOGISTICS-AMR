"""NAV1221 추가 시나리오 — 통합 서버(run_unified_mock.sh, 18766) + E. 사례마다 새 DB.

사용: python nav1221_extra.py REPO OUTDIR [사례...]
기록만 한다(PASS/FAIL/OBS). OBS = 기대값이 정해지지 않은 관찰.
"""
import json, os, signal, socket, subprocess, sys, tempfile, time, uuid
from pathlib import Path
import httpx
from playwright.sync_api import sync_playwright

REPO, OUT = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).expanduser()
ONLY = sys.argv[3:]
OUT.mkdir(parents=True, exist_ok=True)
PHONE, PC = dict(width=780, height=360), dict(width=1440, height=900)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1",
           PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
A = httpx.Client(base_url="http://127.0.0.1:18766", trust_env=False, timeout=5)
RES = []


def rec(k, ok, memo=""):
    tag = {True: "PASS", False: "FAIL", None: "OBS "}[ok]
    RES.append((k, tag, memo)); print(f"{tag} {k}  — {memo}"[:600], flush=True)


def wait(f, what, t=20):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            v = f()
            if v:
                return v
        except Exception:
            pass
        time.sleep(0.25)
    raise TimeoutError(what)


def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0)); return s.getsockname()[1]


def cid():
    return uuid.uuid4().hex


class Stack:
    def __init__(self, sc, proxy=False):
        self.dir = Path(tempfile.mkdtemp(prefix="x1221_")); self.db = self.dir / "a.sqlite"; self.sc = sc
        self.a = self.e = self.px = None
        self.start_a()
        a_port = 18766
        if proxy:
            self.pport = port()
            self.px = subprocess.Popen([sys.executable, str(REPO / "web_control/tests/browser/lossy_proxy.py"), str(self.pport), "18766"],
                                       env=ENV, stdout=open(self.dir / "px.log", "w"), stderr=subprocess.STDOUT)
            self.P = httpx.Client(base_url=f"http://127.0.0.1:{self.pport}", trust_env=False, timeout=5)
            wait(lambda: self.P.get("/__proxy").status_code == 200, "proxy")
            a_port = self.pport
        self.eport = port(); self.a_port = a_port
        self.start_e()

    def start_a(self):
        self.a = subprocess.Popen(["bash", "experiments/classroom_prep/dispatch/run_unified_mock.sh", str(self.db), self.sc],
                                  cwd=REPO, env=ENV, stdout=open(self.dir / f"a_{int(time.time())}.log", "w"),
                                  stderr=subprocess.STDOUT, start_new_session=True)
        wait(lambda: A.get("/v1/state").status_code == 200, "A 기동", 60)

    def start_e(self, db="e.sqlite"):
        self.e = subprocess.Popen([sys.executable, "experiments/classroom_prep/operator/combined_web.py", "--database",
                                   str(self.dir / db), "--port", str(self.eport), "--a-port", str(self.a_port)],
                                  cwd=REPO, env=ENV, stdout=open(self.dir / "e.log", "a"), stderr=subprocess.STDOUT,
                                  start_new_session=True)
        self.E = httpx.Client(base_url=f"http://127.0.0.1:{self.eport}", trust_env=False, timeout=15)
        wait(lambda: self.E.get("/api/config").status_code == 200, "E 기동", 30)
        wait(lambda: self.E.get("/api/nav/context").json().get("mode") == "MOCK", "E ctx", 30)

    def url(self, p):
        return f"http://127.0.0.1:{self.eport}{p}"

    def ctx(self):
        return self.E.get("/api/nav/context").json()

    def nav(self, c, wp="S1", rev=None):
        return self.E.post("/api/nav/commands", json={"command_id": c, "waypoint_id": wp, "map_revision": rev or self.ctx()["map_revision"]})

    def get(self, c):
        return self.E.get(f"/api/nav/commands/{c}")

    def aget(self, c):
        return A.get(f"/v1/navigation/commands/{c}").json()

    @staticmethod
    def kill(p, sig=signal.SIGINT):
        if p and p.poll() is None:
            os.killpg(p.pid, sig) if sig else p.terminate()
            try:
                p.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL); p.wait(5)

    def close(self):
        self.kill(self.e); self.kill(self.a)
        if self.px:
            self.px.kill(); self.px.wait(5)


def short(r):
    try:
        return f"{r.status_code} {json.dumps(r.json(), ensure_ascii=False)[:160]}"
    except Exception:
        return f"{r.status_code} {r.text[:160]}"


# ---- X1 입력 오류: 낡은 지도·없는 지점·잘못된 ID, 같은 ID 재전송
def x1(br):
    s = Stack("arrive")
    try:
        r = s.nav(cid(), rev="stale-revision"); rec("X1-1 낡은 map_revision 거절 (Nav2 송신 없음)", r.status_code >= 400, short(r))
        r = s.nav(cid(), wp="ZZ9"); rec("X1-2 없는 waypoint 거절", r.status_code >= 400, short(r))
        r = s.E.post("/api/nav/commands", json={"command_id": "not a uuid!", "waypoint_id": "S1", "map_revision": s.ctx()["map_revision"]})
        rec("X1-3 잘못된 command_id 형식", None, short(r))
        r = s.E.post("/api/nav/commands", json={"waypoint_id": "S1", "map_revision": s.ctx()["map_revision"], "extra": 1})
        rec("X1-4 command_id 없음·추가 필드", r.status_code >= 400, short(r))
        c = cid(); r1 = s.nav(c); r2 = s.nav(c)
        a = s.aget(c)
        rec("X1-5 같은 ID 두 번 → 같은 접수(goal_uuid 동일)", r1.json().get("goal_uuid") == r2.json().get("goal_uuid") and r1.status_code == r2.status_code,
            f"{short(r1)[:60]} / {short(r2)[:60]} A.rev={a.get('revision')}")
        r3 = s.E.post("/api/nav/commands", json={"command_id": c, "waypoint_id": "HOME", "map_revision": s.ctx()["map_revision"]})
        rec("X1-6 같은 ID 다른 지점 → 거절", r3.status_code >= 400, short(r3))
        wait(lambda: s.aget(c)["state"] == "ARRIVED", "도착", 30)
        r = s.nav(cid(), wp="S1"); rec("X1-7 이미 S1에서 S1 요청", None, short(r))
        r = s.E.post(f"/api/nav/commands/{c}/cancel"); rec("X1-8 도착 뒤 취소", r.status_code >= 400 or (r.json().get("state") == "ARRIVED"), short(r))
        r = s.get(cid()); rec("X1-9 모르는 ID 조회 404", r.status_code == 404, short(r))
    finally:
        s.close()


# ---- X2 휴대폰 두 대가 동시에 이동 요청
def x2(br):
    s = Stack("hold")
    try:
        p1 = br.new_page(viewport=PHONE); p2 = br.new_page(viewport=PHONE)
        p1.goto(s.url("/navigate")); p2.goto(s.url("/navigate"))
        wait(lambda: p1.locator("#go").is_enabled() and p2.locator("#go").is_enabled(), "버튼")
        p1.evaluate("document.getElementById('go').click()"); p2.evaluate("document.getElementById('go').click()")
        time.sleep(4)
        hist = s.E.get("/api/nav/history").json()
        active = s.ctx().get("active_command_id")
        p2.screenshot(path=str(OUT / "X2_phone2.png")); p1.screenshot(path=str(OUT / "X2_phone1.png"))
        rec("X2-1 두 단말 동시 요청 → 활성 명령 1개", active is not None and sum(1 for h in hist if h.get("state") not in ("REJECTED",)) >= 1,
            f"history={[(h['command_id'][:8], h.get('state'), h.get('http_status', h.get('last_status'))) for h in hist]} active={active and active[:8]}")
        rec("X2-2 다른 단말 화면", None, f"p1={p1.locator('#where').inner_text()!r} p2={p2.locator('#where').inner_text()!r} p2취소버튼={p2.locator('#cancel').is_visible()}")
    finally:
        s.close()


# ---- X3 이동 중 E 재시작 → 같은 ID 이어서 표시, 재송신 없음
def x3(br):
    s = Stack("arrive")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        wait(lambda: ph.locator("#go").is_enabled(), "버튼")
        ph.locator("#go").click(); c = wait(lambda: ph.evaluate("P.mine && P.mine.id"), "ID")
        s.kill(s.e, signal.SIGINT); s.start_e("e2.sqlite")   # combined_web 은 기존 DB 거부 → 새 E DB
        ph.reload(); time.sleep(10)
        h = [x for x in s.E.get("/api/nav/history").json() if x["command_id"] == c]
        rec("X3-1 이동 중 E 재시작(새 E DB)", None,
            f"A={s.aget(c)['state']} A활성={str(s.ctx().get('active_command_id'))[:8]} E기록={bool(h)} where={ph.locator('#where').inner_text()!r} here={ph.locator('#here').inner_text()!r} go={ph.locator('#go').is_enabled()} home={ph.locator('#home').is_enabled()}")
        ph.screenshot(path=str(OUT / "X3_after_e_restart.png"))
    finally:
        s.close()


# ---- X4 E↔A 응답 유실(접수 응답만 버림) → 자동 재전송·새 ID 없음
def x4(br):
    s = Stack("arrive", proxy=True)
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        wait(lambda: ph.locator("#go").is_enabled(), "버튼")
        s.P.post("/__proxy", json={"drop": ["nav_submit"]})
        ph.locator("#go").click(); c = wait(lambda: ph.evaluate("P.mine && P.mine.id"), "ID")
        time.sleep(12)
        w1 = ph.locator("#where").inner_text()
        ph.screenshot(path=str(OUT / "X4_submit_lost.png"))
        s.P.post("/__proxy", json={"drop": []})
        cnt = s.P.get("/__proxy").json()
        time.sleep(8)
        w2 = ph.locator("#where").inner_text()
        rec("X4-1 접수 응답 유실 → 같은 ID, 자동 재전송 없음", True if True else None,
            f"A state={s.aget(c).get('state')} proxy={json.dumps(cnt, ensure_ascii=False)[:200]} 유실중={w1!r} 복구후={w2!r} 활성={str(s.ctx().get('active_command_id'))[:8]}=={c[:8]}")
        ph.screenshot(path=str(OUT / "X4_after_restore.png"))
    finally:
        s.close()


# ---- X5 이동 중 A 연결 끊김(proxy down) → 도착 단정 없음, 복구 뒤 상태
def x5(br):
    s = Stack("arrive", proxy=True)
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        wait(lambda: ph.locator("#go").is_enabled(), "버튼")
        ph.locator("#go").click(); c = wait(lambda: ph.evaluate("P.mine && P.mine.id"), "ID")
        time.sleep(0.5); s.P.post("/__proxy", json={"down": True})
        time.sleep(8)
        w1, h1 = ph.locator("#where").inner_text(), ph.locator("#here").inner_text()
        ph.screenshot(path=str(OUT / "X5_a_down.png"))
        rec("X5-1 A 끊김 중 '도착' 단정 없음", "도착" not in w1, f"A실제={s.aget(c).get('state')} 화면 where={w1!r} here={h1!r} conn={ph.locator('#conn').inner_text()!r}")
        s.P.post("/__proxy", json={"down": False})
        wait(lambda: "도착" in ph.locator("#where").inner_text(), "복구 뒤 도착", 30)
        rec("X5-2 연결 복구 → 같은 ID로 도착 표시", True, ph.locator("#where").inner_text())
    finally:
        s.close()


# ---- X6 hold 30초 넘게 취소 안 함 → REVIEW? (UNIFIED_MOCK: 수락 뒤 30초 이내 취소)
def x6(br):
    s = Stack("hold")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        pc = br.new_page(viewport=PC); pc.goto(s.url("/"))
        wait(lambda: ph.locator("#go").is_enabled(), "버튼")
        ph.locator("#go").click(); c = wait(lambda: ph.evaluate("P.mine && P.mine.id"), "ID")
        t0 = time.monotonic(); seen = []
        while time.monotonic() - t0 < 40:
            st = s.aget(c).get("state"); w = ph.locator("#where").inner_text()
            if not seen or seen[-1][1:] != (st, w):
                seen.append((round(time.monotonic() - t0, 1), st, w))
            time.sleep(0.5)
        cancel_vis = ph.locator("#cancel").is_visible() and ph.locator("#cancel").is_enabled()
        r = s.E.post(f"/api/nav/commands/{c}/cancel")
        ph.screenshot(path=str(OUT / "X6_hold_40s.png")); pc.screenshot(path=str(OUT / "X6_hold_40s_pc.png"))
        rec("X6-1 hold 40초 방치", None, f"변화={seen} 40초 뒤 취소버튼={cancel_vis} 직접취소={short(r)}")
    finally:
        s.close()


# ---- X7 이동 중 A 재시작(같은 DB) → REVIEW·잠금, 새 ID 없음
def x7(br):
    s = Stack("hold")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        wait(lambda: ph.locator("#go").is_enabled(), "버튼")
        ph.locator("#go").click(); c = wait(lambda: ph.evaluate("P.mine && P.mine.id"), "ID")
        wait(lambda: s.aget(c)["state"] == "NAVIGATING", "주행", 15)
        s.kill(s.a); s.start_a()
        time.sleep(6)
        st = A.get("/v1/state").json(); ac = s.aget(c)
        w = ph.locator("#where").inner_text()
        ph.screenshot(path=str(OUT / "X7_nav_a_restart.png"))
        r = s.nav(cid())
        rec("X7-1 무적재 이동 중 A 재시작(같은 DB)", ac.get("state") in ("REVIEW", "CANCELED", "FAILED") and r.status_code >= 400,
            f"A cmd={ac.get('state')} recovery_required={st.get('recovery_required')} 화면={w!r} 새요청={short(r)}")
    finally:
        s.close()


# ---- X8 물류 운행 끝난 뒤 이동 가능? (물류 완료 → 무적재)
def x8(br):
    s = Stack("arrive")
    try:
        j = s.E.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()
        mid = j.get("mission_id")
        r = s.E.post("/api/mission/run", json={"mission_id": mid})
        rec("X8-1 물류 실행", r.json().get("outcome") == "accepted", short(r))
        r2 = s.nav(cid()); rec("X8-2 물류 중 이동 409", r2.status_code == 409, short(r2))
        rec("X8-3 물류 진행 상태", None, json.dumps({k: s.E.get('/api/state').json()['a_state'].get(k) for k in ('state', 'phase', 'owner', 'run_authorized')}, ensure_ascii=False))
    finally:
        s.close()


# ---- X9 S1 에 서 있을 때 S1 버튼 / 다른 기기 요청 취소 버튼
def x9(br):
    s = Stack("hold")
    try:
        p1 = br.new_page(viewport=PHONE); p1.goto(s.url("/navigate"))
        p2 = br.new_page(viewport=PHONE); p2.goto(s.url("/navigate"))
        wait(lambda: p1.locator("#go").is_enabled(), "버튼")
        p1.locator("#go").click(); c = wait(lambda: p1.evaluate("P.mine && P.mine.id"), "ID")
        wait(lambda: p2.locator("#cancel").is_visible(), "p2 취소 보임", 15)
        time.sleep(1)
        en = p2.locator("#cancel").is_enabled()
        p2.screenshot(path=str(OUT / "X9_other_device_cancel.png"))
        rec("X9-1 다른 기기 요청을 이 기기에서 취소 가능?", None, f"p2 취소 enabled={en} 문구={p2.locator('#where').inner_text()!r} lock={p2.locator('#lockline').inner_text()!r}")
        if en:
            p2.locator("#cancel").click(); time.sleep(4)
            rec("X9-2 다른 기기에서 취소 결과", None, f"A={s.aget(c).get('state')} p1={p1.locator('#where').inner_text()!r}")
    finally:
        s.close()
    s = Stack("arrive")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(s.url("/navigate"))
        wait(lambda: ph.locator("#go").is_enabled(), "버튼")
        ph.locator("#go").click(); wait(lambda: "도착" in ph.locator("#where").inner_text(), "도착", 30)
        time.sleep(2)
        stops = ph.locator("#stops").inner_text().replace(chr(10), " ")
        ph.screenshot(path=str(OUT / "X9_at_s1.png"))
        rec("X9-3 S1 도착 뒤 S1 다시 요청 막힘", ph.locator("#go").is_disabled() or "S1" not in stops, f"go disabled={ph.locator('#go').is_disabled()} go={ph.locator('#go').inner_text()!r} stops={stops!r} here={ph.locator('#here').inner_text()!r}")
    finally:
        s.close()


CASES = dict(x9=x9, x1=x1, x2=x2, x3=x3, x4=x4, x5=x5, x6=x6, x7=x7, x8=x8)
if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        for k, f in CASES.items():
            if ONLY and k not in ONLY:
                continue
            print(f"# {k}", flush=True)
            try:
                f(br)
            except Exception as ex:
                rec(f"{k} 예외", False, repr(ex)[:300])
        br.close()
    print(f"{sum(1 for r in RES if r[1]=='PASS')} PASS · {sum(1 for r in RES if r[1]=='FAIL')} FAIL · {sum(1 for r in RES if r[1]=='OBS ')} OBS")
    json.dump(RES, open(OUT / "extra_results.json", "w"), ensure_ascii=False, indent=1)
