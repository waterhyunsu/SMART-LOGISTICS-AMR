"""12/28 멘토링 반영 — 휴대폰 인계 화면의 짐 운반 주문 (접힘·현재 위치). 강의실 결합 MOCK(수동 센서) + 중계기.

실행 (저장소 루트, 지도 ~/maps/classroom_20261218_r01):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control:experiments/classroom_prep/operator \\
    python3 web_control/tests/browser/vm/nav1228_mentor.py <캡처 폴더> [o1 u1 ...]
  O1 대기 중 주문 칸·등록 · O2 연타 1건 · O3 응답 유실 → 같은 요청 확인(새로고침 포함) 1건 · O4 주문 한도 잠금 · O5 실행 뒤 주문 칸 숨김
  (미하역 알림은 nav1228_alert.py — A unloading_alert 기준)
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
OUT = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/mentor1228"); OUT.mkdir(parents=True, exist_ok=True)
ONLY = set(sys.argv[2:])
ENV = dict(os.environ, NO_PROXY="127.0.0.1", PYTHONPATH=os.pathsep.join(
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
        self.d = Path(tempfile.mkdtemp(prefix="mt_"))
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
        base = {"drop": [], "delay": 0.0, "down": False, "fail": []}; base.update(cfg)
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


# ---------------------------------------------------------------- O1~O5 짐 운반 주문
def o_cases(br):
    r = Rig()
    try:
        pg = page(br, r, "/handoff")
        vis = pg.locator("#porder").is_visible()
        check("O1-1 대기 중 휴대폰에 주문 칸 표시", vis, text(pg, "#where"))
        check("O0-1 처음에는 지점 선택이 접혀 있고 '짐 운반 주문' 버튼만", pg.locator("#po-open").is_visible() and not pg.locator("#po-detail").is_visible())
        check("O0-2 현재 위치 표시 (A가 준 지점 이름)", text(pg, "#po-here") == "HOME", text(pg, "#po-here"))
        pg.screenshot(path=str(OUT / "O0_closed.png"))
        pg.locator("#po-open").click(); pg.wait_for_timeout(300)
        check("O0-3 버튼 누르면 수거·전달 선택 펼침", pg.locator("#po-detail").is_visible() and not pg.locator("#po-open").is_visible())
        pg.locator("#po-close").click(); pg.wait_for_timeout(300)
        check("O0-4 닫기 누르면 다시 접힘", not pg.locator("#po-detail").is_visible() and pg.locator("#po-open").is_visible())
        pg.locator("#po-open").click(); pg.wait_for_timeout(300)
        check("O1-2 수거·전달 후보에 교실 지점, HOME 없음", "S1" in text(pg, "#po-pick").split() and "G1" in text(pg, "#po-drop").split()
              and "HOME" not in text(pg, "#po-pick") + text(pg, "#po-drop"),
              f"{text(pg, '#po-pick')} / {text(pg, '#po-drop')}")
        check("O1-3 주문 칸 아래쪽(오른쪽)에 무적재 이동 버튼", pg.locator("#navgo").is_visible())
        chip(pg, "po-pick", "G2"); chip(pg, "po-drop", "G2")
        check("O1-7 수거·전달 같은 지점 → 버튼 잠김 + 이유", pg.locator("#po-btn").is_disabled() and "같아요" in text(pg, "#po-msg"), text(pg, "#po-msg"))
        chip(pg, "po-pick", "S2"); chip(pg, "po-drop", "G2")
        check("O1-4 버튼에 고른 경로 표시", "S2 → G2" in text(pg, "#po-btn"), text(pg, "#po-btn"))
        pg.locator("#po-btn").click()
        wait(lambda: "등록됨" in text(pg, "#po-msg"), "등록", 15)
        js = jobs(r)
        check("O1-5 E·A 에 주문 1건 S2→G2", len(js) == 1 and js[0]["pickup"] == "S2" and js[0]["dropoff"] == "G2", str(js[:1]))
        check("O0-5 등록되면 다시 접힘 + 결과 문구 유지", not pg.locator("#po-detail").is_visible() and "등록됨" in text(pg, "#po-msg"))
        wait(lambda: "주문 1건" in text(pg, "#where"), "머리줄", 10)
        check("O1-6 출발 대기 · 주문 1건 + 관제 실행 안내", "출발 대기" in text(pg, "#where") and "관제에서 실행" in text(pg, "#sub"), f"{text(pg, '#where')} / {text(pg, '#sub')}")
        pg.screenshot(path=str(OUT / "O1_order.png"))
        # O2 연타
        n0 = len(jobs(r))
        chip(pg, "po-pick", "S1"); chip(pg, "po-drop", "G1")
        for _ in range(6):
            pg.evaluate("document.getElementById('po-btn').click()")
        pg.wait_for_timeout(2500)
        check("O2 주문 버튼 6번 연타 → 1건만 등록", len(jobs(r)) == n0 + 1, f"{n0} → {len(jobs(r))}")
        # O3 응답 유실
        n0 = len(jobs(r)); a0 = r.count("jobs")
        r.proxy(drop=["jobs"])
        po_open(pg); pg.locator("#po-btn").click()
        t0 = time.monotonic(); wait(lambda: not pg.locator("#po-btn").inner_text().endswith("등록 중") and ("같은 요청 확인" in text(pg, "#po-btn") or "미확인" in text(pg, "#po-msg")), "같은 요청 확인", 120); print("  (유실 응답까지", round(time.monotonic() - t0), "초)", text(pg, "#po-msg"))
        check("O3-1 응답 유실 → '같은 요청 확인', 지점 잠금", "같은 요청 확인" in text(pg, "#po-btn") and pg.locator("#po-pick button").first.is_disabled(), f"{text(pg, '#po-btn')} / {text(pg, '#po-msg')}")
        r.proxy()
        pg.reload(); pg.wait_for_timeout(3000)
        check("O3-2 새로고침해도 같은 요청 유지", "같은 요청 확인" in text(pg, "#po-btn"), text(pg, "#po-btn"))
        pg.locator("#po-btn").click()
        wait(lambda: "등록됨" in text(pg, "#po-msg") or "등록 안 됨" in text(pg, "#po-msg"), "재확인", 20)
        check("O3-3 같은 요청 확인 → 주문은 1건만 늘어남 (A 접수 1회)", len(jobs(r)) == n0 + 1, f"{n0} → {len(jobs(r))} / A jobs {r.count('jobs') - a0}회 전달 / {text(pg, '#po-msg')}")
        # O4 한도
        for _ in range(4):
            po_open(pg)
            if not pg.locator("#po-btn").is_visible() or pg.locator("#po-btn").is_disabled():
                break
            pg.locator("#po-btn").click(); pg.wait_for_timeout(1800)
        pg.wait_for_timeout(1500)
        check("O4 주문 한도 → 주문 버튼 잠김 + 이유", pg.locator("#po-open").is_disabled() and not pg.locator("#po-detail").is_visible() and "최대" in text(pg, "#po-msg"), text(pg, "#po-msg"))
        # O5 실행 뒤
        mid = a_state(r)["mission_id"]
        assert r.e.post("/api/mission/run", json={"mission_id": mid}).json().get("outcome") == "accepted"
        pg.wait_for_timeout(3000)
        check("O5 관제 실행 뒤(운행 중) 주문 칸 숨김", not pg.locator("#porder").is_visible(), text(pg, "#where"))
        check("O-오류 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


CASES = {"o": o_cases}
if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch(args=["--autoplay-policy=no-user-gesture-required"])
        for k, f in CASES.items():
            if ONLY and k not in ONLY:
                continue
            try:
                f(br)
            except Exception as e:
                check(f"{k} 진행 중 오류", False, repr(e)[:300])
        br.close()
    ok = sum(1 for _, v in RES if v)
    print(f"{ok}/{len(RES)} PASS  (강의실 결합 MOCK + 중계기 — 실차 미연결)")
    sys.exit(0 if ok == len(RES) else 1)
