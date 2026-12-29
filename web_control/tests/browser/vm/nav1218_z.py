"""1218 Z 시나리오: 실제 사용 흐름(화면 버튼만), 서버 재시작 뒤 휴대폰, A 끊김, 화면 크기, 목적지 여러 개.

실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/vm/nav1218_z.py ~/nav1218_shots/z [z1 z3 ...]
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
OP = REPO / "experiments/classroom_prep/operator"
TOOLS = REPO / "web_control/tools/classroom"
SHOTS = Path(sys.argv[1]); SHOTS.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
RES, OBS = [], []
PHONE, PC = dict(width=780, height=360), dict(width=1440, height=900)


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


class Pair:
    def __init__(self, scenario="arrive", ap=None, ep=None, room=False):
        self.room = room   # True: E 는 강의실 지도, A 는 원래 지점(S1·HOME) — 지도 버전이 서로 다른 상황
        self.scenario, self.ap, self.ep = scenario, ap or port(), ep or port()
        self.e = httpx.Client(base_url=f"http://127.0.0.1:{self.ep}", trust_env=False, timeout=10)
        self.up()

    def up(self):
        self.d = tempfile.mkdtemp(prefix="z_")
        self.a_p = subprocess.Popen([sys.executable, *([str(TOOLS / "combined_mock_sensors.py"), "--a-stops"] if self.room else [str(OP / "combined_mock.py")]), "--database", f"{self.d}/a.sqlite",
                                     "--scenario", self.scenario, "--port", str(self.ap)], cwd=REPO, env=ENV,
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.5)
        self.start_e()

    def start_e(self, db="e.sqlite"):
        self.e_p = subprocess.Popen([sys.executable, str(TOOLS / "combined_web_classroom.py" if self.room else OP / "combined_web.py"), "--database", f"{self.d}/{db}",
                                     "--port", str(self.ep), "--a-port", str(self.ap)], cwd=REPO, env=ENV,
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        wait(lambda: self.e.get("/api/config").status_code == 200, "E 기동")

    def down(self):
        for p in (self.e_p, self.a_p):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()

    def url(self, path):
        return f"http://127.0.0.1:{self.ep}{path}"

    def a(self):
        return self.e.get("/api/state").json()["a_state"]


def txt(pg, *ids):
    return " | ".join(pg.locator(f"#{i}").inner_text().replace("\n", " ") for i in ids)


def shot(pg, n):
    pg.wait_for_timeout(700); pg.screenshot(path=str(SHOTS / f"{n}.png"))


def pc_order(pc, pu, do):
    pc.select_option("select[name=pickup]", pu); pc.select_option("select[name=dropoff]", do)
    pc.locator("button[type=submit]", has_text="주문 등록").first.click()
    pc.wait_for_timeout(1800)
    nb = pc.locator("#new-job")
    if nb.is_visible():
        nb.click(); pc.wait_for_timeout(500)


# ------------------------------------------------------------------ Z1·Z2 화면 버튼만으로 실제 흐름
def z1_full_ui(br):
    """PC 화면으로 주문 2건(사용자 재현)·실행, 휴대폰 인계 화면 버튼으로 적재·하역, '무적재 이동' 버튼 → S1 → HOME."""
    p = Pair("arrive")
    try:
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        ho = br.new_page(viewport=PHONE, has_touch=True); ho.goto(p.url("/handoff"))
        pc.wait_for_timeout(2500)
        pc_order(pc, "PICKUP_1", "DROP_1"); pc_order(pc, "DROP_1", "HOME")
        n = len(p.e.get("/api/job-requests").json())
        check("Z1-1 PC 화면으로 주문 2건 등록", n == 2, f"{n}건")
        wait(lambda: not pc.locator("#run-btn").is_disabled(), "실행 버튼", 20)
        pc.locator("#run-btn").click()
        guide, presses = [], 0
        end = time.monotonic() + 180
        while time.monotonic() < end:
            a = p.a()
            if a["mission_status"] == "completed":
                break
            if ho.locator("#navframe").is_visible():
                guide.append("!! 운행 중 이동 조작 보임")
            btn = ho.locator("#btn")
            if btn.is_visible() and not btn.is_disabled():
                g = txt(ho, "where", "say")
                if not guide or guide[-1] != g:
                    guide.append(g)
                    if presses < 5:
                        shot(ho, f"Z1_handoff_{presses}")
                btn.click(); presses += 1
                ho.wait_for_timeout(1500)
            time.sleep(.4)
        observe("Z1-2 휴대폰 인계 안내 순서", " ⟶ ".join(guide))
        done = p.a()["mission_status"] == "completed"
        check("Z1-3 휴대폰 인계 버튼만으로 완료, 운행 중엔 인계 화면만", done and not any("!!" in g for g in guide), f"누름 {presses}회")
        d1 = [g for g in guide if "DROP_1" in g]
        check("Z1-4 DROP_1 첫 안내가 하역(꺼내기)", d1 and ("하역" in d1[0] or "꺼내" in d1[0]), str(d1[:2]))
        wait(lambda: navopen(ho), "무적재 조작", 15)
        fr = ho.frame_locator("#navframe"); ho.wait_for_timeout(2500)
        shot(ho, "Z1_handoff_done")
        check("Z1-5 운행 끝·칸 빔 → 같은 인계 화면 안에 이동 조작, 목적지 하나라 미리 선택",
              ho.url.endswith("/handoff") and "이동 요청" in fr.locator("#go").inner_text() and not fr.locator("#go").is_disabled(),
              fr.locator("#go").inner_text())
        fr.locator("#go").click()
        wait(lambda: "도착" in fr.locator("#where").inner_text(), "S1 도착", 30)
        ho.wait_for_timeout(2500)
        # combined_web.py 는 지도를 주지 않는다 → 좌표를 대조할 수 없으므로 지점 이름을 단정하지 않는다 (지도가 있을 때는 nav1218_here·stops)
        check("Z1-6b 지도 없음: '지금 S1에 있어요'라고 단정하지 않음, HOME 복귀는 가능",
              "지금 S1에 있어요" not in fr.locator("#go").inner_text() and not fr.locator("#home").is_disabled(),
              fr.locator("#go").inner_text() + " | " + fr.locator("#home").inner_text())
        check("Z1-6 S1 도착 표시, 현재 위치는 '지점 미확인' (지도 없음)", "S1 도착" in fr.locator("#where").inner_text() and fr.locator("#here").inner_text() == "지점 미확인", fr.locator("#where").inner_text() + " | " + fr.locator("#here").inner_text())
        wait(lambda: not fr.locator("#home").is_disabled(), "HOME 버튼", 10)
        fr.locator("#home").click()
        wait(lambda: "HOME" in fr.locator("#where").inner_text() and "도착" in fr.locator("#where").inner_text(), "HOME 도착", 30)
        ho.wait_for_timeout(2500)
        check("Z1-7 HOME 도착 표시, 현재 위치는 '지점 미확인' (지도 없음)", "HOME 도착" in fr.locator("#where").inner_text() and fr.locator("#here").inner_text() == "지점 미확인", fr.locator("#where").inner_text() + " | " + fr.locator("#here").inner_text())
        check("Z1-8 지도 없음: '지금 HOME에 있어요'라고 단정하지 않음, S1 이동은 가능",
              "지금 HOME에 있어요" not in fr.locator("#home").inner_text() and not fr.locator("#go").is_disabled(),
              fr.locator("#home").inner_text() + " | " + fr.locator("#go").inner_text())
        shot(ho, "Z1_nav_home")
    finally:
        p.down()


# ------------------------------------------------------------------ Z3 서버 재시작 뒤 휴대폰에 남은 옛 요청
def z3_stale_phone(br):
    """hold 로 이동 중인 휴대폰 → 서버 둘 다 새 DB 로 재시작(같은 포트) → 결과를 모르는 요청을 버리지 않고 잠그는지 (12/28 A 검토 규칙)."""
    ap, ep = port(), port()
    p = Pair("hold", ap, ep)
    ctx = br.new_context(viewport=PHONE, has_touch=True)
    try:
        ph = ctx.new_page(); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2000)
        ph.locator("#go").click()
        wait(lambda: "이동 중" in ph.locator("#where").inner_text(), "이동 중", 15)
        old = p.e.get("/api/nav/context").json()["active_command_id"]
        p.down(); time.sleep(1)
        p.scenario = "arrive"; p.up()
        ph.reload(); ph.wait_for_timeout(6000)
        t = txt(ph, "where", "say", "lockline")
        observe("Z3-1 재시작 뒤 같은 휴대폰 화면", t)
        shot(ph, "Z3_after_restart")
        check("Z3-2 결과를 모르는 옛 요청 → 새 이동 잠금 + 관제에 알리라는 안내", ph.locator("#go").is_disabled() and "이동 기록 없음" in t and "관제 담당자" in txt(ph, "sub"), t)
        c = p.e.get("/api/nav/context").json()
        check("Z3-3 옛 요청을 새 서버에 다시 보내지 않음 (로봇 그대로)", c["active_command_id"] is None and p.e.get(f"/api/nav/commands/{old}").status_code == 404, str(c["active_command_id"]))
    finally:
        p.down(); ctx.close()


# ------------------------------------------------------------------ Z4 A 끊김
def z4_a_down(br):
    """A 끊김: 짐 검사는 모름(known=False) → E 가 409 로 막지 않고 503(결과 모름), 500 없음, 화면 잠김."""
    p = Pair("arrive")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        p.a_p.terminate(); p.a_p.wait(10); time.sleep(2.5)
        r = p.e.post("/api/nav/commands", json={"command_id": "z4".ljust(32, "0"), "waypoint_id": "S1", "map_revision": "classroom-example-01"})
        sm = p.e.get("/api/nav/summary").json()
        check("Z4-1 A 끊김 → 직접 요청 503, 짐 상태 모름", r.status_code == 503 and sm["cargo"]["known"] is False, f"{r.status_code} {r.text[:80]} cargo={sm['cargo']}")
        ph.wait_for_timeout(2000)
        check("Z4-2 화면: 로봇 응답 없음·이동 잠김", ph.locator("#go").is_disabled() and "응답 없음" in txt(ph, "conn", "lockline", "where"),
              txt(ph, "conn", "lockline"))
    finally:
        p.down()


# ------------------------------------------------------------------ Z5 화면 크기 (새 버튼 포함)
def z5_layout(br):
    """새 버튼이 보이는 상태의 /navigate·/handoff 를 여러 크기로 — 가로 넘침·버튼 화면 밖 없음."""
    p = Pair("arrive")
    try:
        mid = p.e.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()["mission_id"]
        sizes = [(780, 360), (780, 300), (740, 340), (360, 780), (412, 915), (1280, 720)]
        bad = []
        # 완료 상태(무적재 버튼 보임)와 운행 중(인계 화면 버튼 보임) 두 번
        for phase in ("idle", "running"):
            if phase == "running":
                time.sleep(1); p.e.post("/api/mission/run", json={"mission_id": mid}); time.sleep(2)
            for w, h in sizes:
                for path, sel in (("/navigate", "#tohandoff"), ("/handoff", "#navframe")):
                    pg = br.new_page(viewport=dict(width=w, height=h)); pg.goto(p.url(path)); pg.wait_for_timeout(1800)
                    ov = pg.evaluate("document.documentElement.scrollWidth > window.innerWidth + 1")
                    loc = pg.locator(sel)
                    vis = loc.is_visible()
                    box = loc.bounding_box() if vis else None
                    out = box and (box["x"] < 0 or box["x"] + box["width"] > w + 1)
                    if ov or out:
                        bad.append(f"{phase} {path} {w}x{h} 넘침={ov} 버튼밖={bool(out)}")
                    if (w, h) in ((780, 300), (360, 780)) and vis:
                        shot(pg, f"Z5_{phase}{path.replace('/', '_')}_{w}x{h}")
                    pg.close()
        check("Z5 6개 크기 × 2화면 × 2상태 — 가로 넘침·버튼 화면 밖 없음", not bad, str(bad))
    finally:
        p.down()


# ------------------------------------------------------------------ Z6 목적지 여러 개
def z6_multi_stop(br):
    """A 가 목적지를 여럿 주면(브라우저에서 응답에 S2 추가) 미리 고르지 않고, 고른 지점으로 요청."""
    p = Pair("arrive")
    try:
        pg = br.new_page(viewport=PHONE)
        sent = []

        def ctx_route(route):
            resp = route.fetch(); body = resp.json()
            if isinstance(body.get("waypoints"), list) and "S2" not in body["waypoints"]:
                body["waypoints"] = ["S1", "S2", "HOME"]
            route.fulfill(response=resp, json=body)
        pg.route("**/api/nav/context", ctx_route)
        pg.on("request", lambda rq: sent.append(rq.post_data) if rq.method == "POST" and rq.url.endswith("/api/nav/commands") else None)
        pg.goto(p.url("/navigate")); pg.wait_for_timeout(2500)
        stops = [b.inner_text() for b in pg.locator("#stops button").all()]
        check("Z6-1 목적지 S1·S2 표시, HOME 은 따로", stops == ["S1", "S2"], str(stops))
        check("Z6-2 여러 개면 미리 고르지 않음 → 이동 버튼 잠김 '목적지를 고르세요'",
              pg.locator("#go").is_disabled() and "목적지를 고르세요" in pg.locator("#go").inner_text(), pg.locator("#go").inner_text())
        pg.locator("#stops button", has_text="S2").click(); pg.wait_for_timeout(300)
        check("Z6-3 S2 고르면 '현재 위치 → S2 이동 요청'", "S2" in pg.locator("#go").inner_text() and not pg.locator("#go").is_disabled(),
              pg.locator("#go").inner_text())
        pg.locator("#go").click(); pg.wait_for_timeout(2500)
        body = json.loads(sent[0]) if sent else {}
        check("Z6-4 요청은 고른 S2 로 (A MOCK 은 S2 를 몰라 거절)", body.get("waypoint_id") == "S2", f"{body} | {txt(pg, 'where', 'sub')}")
        observe("Z6-5 S2 거절 화면", txt(pg, "where", "say", "sub"))
        shot(pg, "Z6_s2_rejected")
    finally:
        try:
            pg.unroute("**/api/nav/context"); pg.close()
        except Exception:
            pass
        p.down()


def z7_same_db_keeps(br):
    """E 를 같은 DB 로 재시작(운영과 같음) → 휴대폰은 이동 중 요청을 버리지 않고 같은 번호로 이어서 조회."""
    d = tempfile.mkdtemp(prefix="z7_"); ep = port()
    env = dict(os.environ, NO_PROXY="127.0.0.1", RUN_MODE="MOCK", NAV_MODE="MOCK", AUTO_SYNC="1", DB_PATH=f"{d}/e.sqlite")
    env.pop("PYTHONPATH", None)
    E = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
    def start():
        pr = subprocess.Popen([sys.executable, "-m", "uvicorn", "app.main:app", "--port", str(ep)], cwd=REPO / "web_control",
                              env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        wait(lambda: E.get("/api/config").status_code == 200, "E"); return pr
    u = start(); ctx = br.new_context(viewport=PHONE)
    try:
        sid = E.get("/api/nav/config").json()["store_id"]
        E.post("/api/nav/mock/ready", json={"ok": True})
        ph = ctx.new_page(); ph.goto(f"http://127.0.0.1:{ep}/navigate"); ph.wait_for_timeout(2000)
        ph.locator("#go").click(); ph.wait_for_timeout(2000)
        before = ph.locator("#where").inner_text()
        mine = ph.evaluate("P.mine && P.mine.id")
        u.terminate(); u.wait(10); u = start()
        sid2 = E.get("/api/nav/config").json()["store_id"]
        ph.reload(); ph.wait_for_timeout(3000)
        after = ph.locator("#where").inner_text(); mine2 = ph.evaluate("P.mine && P.mine.id")
        check("Z7 같은 DB 재시작 → store_id 같음, 휴대폰이 같은 요청 번호 유지·이어서 표시",
              sid == sid2 and mine and mine == mine2 and "S1" in after, f"{before} → {after} id={str(mine)[:8]}/{str(mine2)[:8]}")
    finally:
        u.terminate(); u.wait(10); ctx.close()


CASES = [z1_full_ui, z3_stale_phone, z4_a_down, z5_layout, z6_multi_stop, z7_same_db_keeps]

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
