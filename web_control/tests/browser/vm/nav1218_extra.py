"""1218 추가 시나리오 (기존 combined_scenarios / combined_more 와 겹치지 않는 것).

실행 (저장소 루트, moveit-slots venv):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/vm/nav1218_extra.py ~/nav1218_shots/extra [x1 x5 ...]

저장소 파일은 수정하지 않는다. combined_scenarios 의 Pair·check 를 그대로 쓴다.
'관찰' 항목은 정해진 기대값이 없어서 결과만 적는다 (PASS/FAIL 집계에서 뺀다).
"""
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Barrier

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "web_control/tests/browser"))
import combined_scenarios as C  # noqa: E402
from combined_scenarios import PC, PHONE, Pair, check, cid, note, shot  # noqa: E402
from playwright.sync_api import sync_playwright  # noqa: E402

OBS = []


def observe(name, detail):
    OBS.append((name, detail))
    print(f"OBS  {name}  — {detail}", flush=True)


def body(page):
    return page.evaluate("document.body.innerText")


def cmd(p, c):
    return p.e.get(f"/api/nav/commands/{c}").json()


def drive_logistics(p, mid, t=120, on_tick=None):
    end = time.monotonic() + t
    while time.monotonic() < end:
        a = p.state()["a_state"]
        if a["mission_status"] == "completed":
            return True
        if a["waiting_confirmation"] and a.get("current_goal"):
            p.e.post("/api/handoffs", json={"mission_id": mid, "step_id": a["current_goal"]["step_id"]})
        if on_tick:
            on_tick(a)
        time.sleep(.5)
    return False


def js_errors(page):
    errs = []
    page.on("pageerror", lambda e: errs.append(str(e)))
    page.on("console", lambda m: errs.append(m.text) if m.type == "error" else None)
    return errs


# ---------------------------------------------------------------- A 상태 시나리오
def x1_not_ready(br):
    """A not-ready: 무적재 409 not_ready, 화면 잠금, 물류 실행은 어떻게 되는지."""
    p = Pair("not-ready")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2500)
        cx = p.ctx()
        check("X1-1 not-ready context ready!=true", cx.get("ready") is not True, json.dumps(cx, ensure_ascii=False)[:200])
        check("X1-2 [화면 잠금] 휴대폰 이동 버튼 잠김", ph.locator("#go").is_disabled(), ph.locator("#lockline").inner_text())
        r = p.nav(cid(0xA101))
        check("X1-3 [A 거절] 무적재 409 not_ready", r.status_code == 409 and r.json().get("reason") == "not_ready", r.text)
        mid = p.order()
        r = p.run(mid, "not-ready 중 물류 실행")
        observe("X1-4 not-ready 중 물류 실행 응답", f"{r.status_code} {r.text[:200]}")
        shot(ph, "X1_not_ready_phone")
    finally:
        p.close()


def x2_busy(br):
    """A busy(logistics_busy 표시): 무적재 거절 사유와 화면."""
    p = Pair("busy")
    try:
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2500)
        cx = p.ctx()
        observe("X2-1 busy context", json.dumps(cx, ensure_ascii=False)[:250])
        check("X2-2 [화면 잠금] 휴대폰 이동 버튼 잠김", ph.locator("#go").is_disabled(), ph.locator("#lockline").inner_text())
        r = p.nav(cid(0xA201))
        check("X2-3 [A 거절] 무적재 409 (owner_busy/not_ready)", r.status_code == 409, r.text)
        observe("X2-4 busy 거절 사유", r.text)
        observe("X2-5 busy 휴대폰 문구", ph.locator("#lockline").inner_text() + " / " + ph.locator("#say").inner_text())
        shot(ph, "X2_busy_phone")
    finally:
        p.close()


def x3_obstacle_full(br):
    """obstacle: WAITING_OBSTACLE → NAVIGATING → ARRIVED 전 구간 잠금, 도착 뒤 물류 수락."""
    p = Pair("obstacle")
    try:
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        mid = p.order()
        r = p.nav(cid(0xA301))
        check("X3-1 무적재 접수 200", r.status_code == 200, r.text)
        seen, rejected = [], []
        end = time.monotonic() + 30
        while time.monotonic() < end:
            st = cmd(p, cid(0xA301)).get("state")
            if not seen or seen[-1] != st:
                seen.append(st)
                if st in ("WAITING_OBSTACLE", "NAVIGATING", "ACCEPTED"):
                    rr = p.run(mid, f"{st} 중 물류 실행")
                    rejected.append((st, rr.json().get("reason")))
            if st in ("ARRIVED", "FAILED", "CANCELED", "REVIEW"):
                break
            time.sleep(.1)
        observe("X3-2 상태 순서", " → ".join(map(str, seen)))
        check("X3-3 WAITING_OBSTACLE 거침", "WAITING_OBSTACLE" in seen, str(seen))
        check("X3-4 [A 거절] 이동 각 단계에서 물류 owner_busy", rejected and all(x[1] == "owner_busy" for x in rejected), str(rejected))
        check("X3-5 최종 ARRIVED", seen[-1] == "ARRIVED", str(seen))
        p.wait(lambda: p.state()["nav"]["lock"] is None, "잠금 해제", 10)
        pc.wait_for_timeout(1500)
        check("X3-6 도착 뒤 PC 실행 버튼 열림", not pc.locator("#run-btn").is_disabled(), C.run_btn(pc)[1])
        r = p.run(mid, "도착 뒤 물류 실행")
        check("X3-7 도착 뒤 물류 accepted", r.json().get("outcome") == "accepted", r.text)
    finally:
        p.close()


# ---------------------------------------------------------------- 연타·동시
def x4_burst_diff_ids(br):
    """서로 다른 ID 10개 동시 → 정확히 1개만 200."""
    p = Pair("hold")
    try:
        bar = Barrier(10)

        def go(i):
            bar.wait(5)
            return p.nav(cid(0xA400 + i), label=f"동시 무적재 #{i}")
        with ThreadPoolExecutor(10) as pool:
            rs = list(pool.map(go, range(10)))
        ok = [r for r in rs if r.status_code == 200]
        others = sorted({f"{r.status_code}:{r.json().get('reason')}" for r in rs if r.status_code != 200})
        check("X4-1 다른 ID 10개 동시 → 200 하나", len(ok) == 1, f"200={len(ok)} 나머지={others}")
        check("X4-2 나머지는 409", all(r.status_code == 409 for r in rs if r.status_code != 200), str(others))
        observe("X4-3 나머지 사유", str(others))
        cx = p.ctx()
        check("X4-4 A 활성 명령 = 200 받은 ID", cx["active_command_id"] == ok[0].json()["command_id"] if ok else False,
              str(cx.get("active_command_id")))
    finally:
        p.close()


def x5_burst_same_id(br):
    """같은 ID·같은 내용 10개 동시 → 모두 같은 영수증, A 명령 하나."""
    p = Pair("hold")
    try:
        bar = Barrier(10)

        def go(i):
            bar.wait(5)
            return p.nav(cid(0xA500), label=f"같은 ID 동시 #{i}")
        with ThreadPoolExecutor(10) as pool:
            rs = list(pool.map(go, range(10)))
        codes = sorted({r.status_code for r in rs})
        goals = {r.json().get("goal_uuid") for r in rs if r.status_code == 200}
        check("X5-1 같은 ID 10개 동시 → 전부 200", codes == [200], str(codes))
        check("X5-2 goal_uuid 하나", len(goals) == 1, str(goals))
        hist = [h for h in p.e.get("/api/nav/history").json() if h["command_id"] == cid(0xA500)]
        observe("X5-3 E 기록 (attempts)", json.dumps(hist[0] if hist else None, ensure_ascii=False)[:200])
    finally:
        p.close()


def x6_mixed_burst(br):
    """물류 실행 5 + 무적재 5 동시, 5회 반복 → 매번 한쪽만."""
    res = []
    for k in range(5):
        p = Pair("hold")
        try:
            mid = p.order()
            bar = Barrier(10)

            def go(i):
                bar.wait(5)
                if i % 2:
                    return ("run", p.run(mid, f"혼합#{k} 물류{i}"))
                return ("nav", p.nav(cid(0xA600 + k * 16 + i), label=f"혼합#{k} 무적재{i}"))
            with ThreadPoolExecutor(10) as pool:
                rs = list(pool.map(go, range(10)))
            navok = sum(1 for t, r in rs if t == "nav" and r.status_code == 200)
            runok = sum(1 for t, r in rs if t == "run" and r.json().get("outcome") == "accepted")
            st = p.state()["a_state"]
            res.append(f"nav={navok} run={runok}")
            check(f"X6-{k} 혼합 10건 동시 → 한쪽 하나만", (navok, runok) in ((1, 0), (0, 1)) or (navok == 0 and runok >= 1 and st["run_authorized"]),
                  f"nav200={navok} run_accepted={runok} run_authorized={st['run_authorized']} active={p.ctx()['active_command_id']}")
            check(f"X6-{k}b 양쪽 동시 점유 없음", not (st["run_authorized"] and p.ctx()["active_command_id"]),
                  f"run_authorized={st['run_authorized']} active={p.ctx()['active_command_id']}")
        finally:
            p.close()
    observe("X6 승자 분포", str(res))


# ---------------------------------------------------------------- 취소·입력
def x7_cancel_edges(br):
    """취소 두 번, 도착 뒤 취소, 남의 ID 취소."""
    p = Pair("hold")
    try:
        p.nav(cid(0xA701))
        p.wait(lambda: cmd(p, cid(0xA701)).get("state") in ("ACCEPTED", "NAVIGATING"), "접수", 10)
        r1 = note("취소 1", p.e.post(f"/api/nav/commands/{cid(0xA701)}/cancel"))
        r2 = note("취소 2 (바로)", p.e.post(f"/api/nav/commands/{cid(0xA701)}/cancel"))
        check("X7-1 첫 취소 200", r1.status_code == 200, r1.text)
        check("X7-2 두 번째 취소 200(같은 결과) 또는 409, 5xx 아님", r2.status_code in (200, 409), r2.text)
        observe("X7-3 두 번째 취소 응답", f"{r2.status_code} {r2.text[:160]}")
        p.wait(lambda: cmd(p, cid(0xA701)).get("state") == "CANCELED", "CANCELED", 10)
        r3 = note("CANCELED 뒤 취소", p.e.post(f"/api/nav/commands/{cid(0xA701)}/cancel"))
        observe("X7-4 CANCELED 뒤 취소", f"{r3.status_code} {r3.text[:160]}")
        check("X7-5 CANCELED 뒤 취소가 상태를 바꾸지 않음", cmd(p, cid(0xA701)).get("state") == "CANCELED")
    finally:
        p.close()
    p = Pair("arrive")
    try:
        p.nav(cid(0xA702))
        p.wait(lambda: cmd(p, cid(0xA702)).get("state") == "ARRIVED", "ARRIVED", 20)
        r = note("ARRIVED 뒤 취소", p.e.post(f"/api/nav/commands/{cid(0xA702)}/cancel"))
        check("X7-6 ARRIVED 뒤 취소 → ARRIVED 유지", cmd(p, cid(0xA702)).get("state") == "ARRIVED", f"{r.status_code} {r.text[:160]}")
        check("X7-7 ARRIVED 뒤 취소해도 잠금 안 생김", (time.sleep(1.5) or True) and p.state()["nav"]["lock"] is None,
              str(p.state()["nav"]["lock"]))
    finally:
        p.close()


def x8_input_more(br):
    """기존 M9 외 입력: 없는 지점, 빈 값, JSON 아님, 배열, 숫자 ID, 대문자 ID, 물류 입력 오류."""
    p = Pair("arrive")
    try:
        rev = p.ctx()["map_revision"]
        cases = [
            ("없는 지점 S99", {"command_id": cid(0xA801), "waypoint_id": "S99", "map_revision": rev}, (409, 422)),
            ("빈 지점", {"command_id": cid(0xA802), "waypoint_id": "", "map_revision": rev}, (409, 422)),
            ("숫자 ID", {"command_id": 123, "waypoint_id": "S1", "map_revision": rev}, (422,)),
            ("65자 ID", {"command_id": "a" * 65, "waypoint_id": "S1", "map_revision": rev}, (422,)),
            ("대문자 ID", {"command_id": cid(0xA803).upper(), "waypoint_id": "S1", "map_revision": rev}, (200, 422)),
            ("배열 ID", {"command_id": ["x"], "waypoint_id": "S1", "map_revision": rev}, (422,)),
            ("필드 누락", {"command_id": cid(0xA804), "waypoint_id": "S1"}, (422,)),
            ("배열 본문", [1, 2], (422,)),
        ]
        for label, js, ok in cases:
            r = note(label, p.e.post("/api/nav/commands", json=js))
            if r.status_code >= 500:
                p.e = C.httpx.Client(base_url=f"http://127.0.0.1:{p.e_port}", trust_env=False, timeout=10)
            check(f"X8 {label} → {ok}", r.status_code in ok, f"{r.status_code} {r.text[:150]}")
            if r.status_code == 200:
                p.e.post(f"/api/nav/commands/{js['command_id']}/cancel")
                time.sleep(2.5)
        r = note("JSON 아님", p.e.post("/api/nav/commands", content=b"not json", headers={"content-type": "application/json"}))
        check("X8 JSON 아님 → 422", r.status_code == 422, f"{r.status_code} {r.text[:150]}")
        hist = p.e.get("/api/nav/history").json()
        check("X8 잘못된 입력이 E 기록·A 활성 명령을 만들지 않음", p.ctx()["active_command_id"] is None,
              f"history={len(hist)}")
        r = note("없는 미션 실행", p.e.post("/api/mission/run", json={"mission_id": "nope"}))
        check("X8 없는 mission_id 실행 → 4xx, 실행 안 됨", 400 <= r.status_code < 500 and not p.state()["a_state"]["run_authorized"],
              f"{r.status_code} {r.text[:150]}")
        r = note("주문 같은 지점", p.e.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "PICKUP_1"}))
        check("X8 같은 지점 주문 → 422", r.status_code == 422, f"{r.status_code} {r.text[:150]}")
    finally:
        p.close()


# ---------------------------------------------------------------- 재시작
def x9_e_restart_same_db(br):
    """E 재시작(실행기 규칙상 새 E DB) — 물류 실행 중 / 무적재 이동 중 각각 잠금 유지."""
    p = Pair("arrive")
    try:
        mid = p.order()
        p.run(mid)
        p.wait(lambda: p.ctx()["blocked_reason"] == "owner_busy", "owner_busy")
        p.e_proc.terminate(); p.e_proc.wait(10)
        p.e_proc = subprocess.Popen(
            [sys.executable, str(C.OP / "combined_web.py"), "--database", str(p.dir / "e2.sqlite"),
             "--port", str(p.e_port), "--a-port", str(p.a_port)], env=C.ENV,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        p.wait(lambda: p.e.get("/api/config").status_code == 200, "E 재기동")
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2500)
        check("X9-1 물류 중 E 재시작(새 DB) → 휴대폰 잠김", ph.locator("#go").is_disabled(), ph.locator("#lockline").inner_text())
        r = p.nav(cid(0xA901))
        check("X9-2 [A 거절] 재시작 뒤 무적재 409 owner_busy", r.status_code == 409 and r.json().get("reason") == "owner_busy", r.text)
        check("X9-3 재시작 뒤에도 물류 끝까지 완료", drive_logistics(p, mid))
        p.wait(lambda: p.ctx()["blocked_reason"] is None, "해제", 10)
        ph.wait_for_timeout(2000)
        check("X9-4 완료 뒤 휴대폰 열림", not ph.locator("#go").is_disabled())
        shot(ph, "X9_after_restart_phone")
    finally:
        p.close()
    p = Pair("hold")
    try:
        p.nav(cid(0xA902))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "잠금")
        p.e_proc.terminate(); p.e_proc.wait(10)
        p.e_proc = subprocess.Popen(
            [sys.executable, str(C.OP / "combined_web.py"), "--database", str(p.dir / "e3.sqlite"),
             "--port", str(p.e_port), "--a-port", str(p.a_port)], env=C.ENV,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        p.wait(lambda: p.e.get("/api/config").status_code == 200, "E 재기동")
        pc = br.new_page(viewport=PC); pc.goto(p.url("/")); ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        p.wait(lambda: p.state()["nav"]["lock"] is not None, "잠금 복원", 10)
        pc.wait_for_timeout(2000)
        dis, why = C.run_btn(pc)
        check("X9-5 무적재 중 E 재시작(새 DB) → PC 실행 잠김", dis, why)
        check("X9-6 휴대폰이 같은 ID 이어서 표시", cid(0xA902)[:6] in body(ph) or "이동 중" in body(ph), ph.locator("#where").inner_text())
        shot(pc, "X9_nav_restart_pc"); shot(ph, "X9_nav_restart_phone")
    finally:
        p.close()


def x10_a_restart_logistics(br):
    """물류 실행 중 A 재시작 — 점유가 풀려 무적재가 열리면 안 됨 (A 문서: 중단된 물류는 검토 전 점유 유지)."""
    p = Pair("arrive")
    try:
        mid = p.order()
        p.run(mid)
        p.wait(lambda: p.ctx()["blocked_reason"] == "owner_busy", "owner_busy")
        p.stop_a(); time.sleep(1); p.start_a()
        time.sleep(3)
        cx = p.ctx()
        observe("X10-1 A 재시작 뒤 context", json.dumps(cx, ensure_ascii=False)[:250])
        r = p.nav(cid(0xAA01))
        check("X10-2 [A 거절] A 재시작 뒤 무적재 거절(409)", r.status_code == 409, r.text)
        observe("X10-3 거절 사유", r.text)
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2500)
        check("X10-4 [화면 잠금] 휴대폰 잠김", ph.locator("#go").is_disabled(), ph.locator("#lockline").inner_text())
        mid2 = p.order()
        r = p.run(mid2, "A 재시작 뒤 새 물류")
        observe("X10-5 A 재시작 뒤 새 물류 실행", f"{r.status_code} {r.text[:200]}")
        shot(ph, "X10_a_restart_phone")
    finally:
        p.close()


# ---------------------------------------------------------------- 화면
def x11_ui_flow(br):
    """휴대폰 UI 만으로: 이동 → 새로고침 연타 → 이동 취소 버튼 → 문구, 콘솔 오류 없음."""
    p = Pair("hold")
    try:
        ph = br.new_page(viewport=PHONE); errs = js_errors(ph); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2000)
        pc = br.new_page(viewport=PC); errs_pc = js_errors(pc); pc.goto(p.url("/"))
        p.order()
        ph.locator("#go").click()
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "잠금", 10)
        for _ in range(5):
            ph.reload(); ph.wait_for_timeout(300)
        ph.wait_for_timeout(2000)
        check("X11-1 새로고침 5번 뒤에도 '이동 중' 유지, 이동 버튼 잠김", "이동 중" in ph.locator("#where").inner_text() and ph.locator("#go").is_disabled(),
              ph.locator("#where").inner_text())
        n = len(p.e.get("/api/nav/history").json())
        check("X11-2 새로고침이 새 명령을 만들지 않음", n == 1, f"history={n}")
        check("X11-3 취소 버튼 보이고 눌림", ph.locator("#cancel").is_visible() and not ph.locator("#cancel").is_disabled())
        ph.locator("#cancel").click()
        ph.wait_for_timeout(500)
        observe("X11-4 취소 직후 문구", ph.locator("#where").inner_text() + " / " + ph.locator("#say").inner_text())
        p.wait(lambda: "취소" in ph.locator("#where").inner_text() + ph.locator("#say").inner_text(), "취소 문구", 15)
        ph.wait_for_timeout(3000)
        observe("X11-5 취소 뒤 문구", ph.locator("#where").inner_text() + " / " + ph.locator("#say").inner_text() + " / " + ph.locator("#lockline").inner_text())
        check("X11-6 취소 뒤 이동 버튼 잠김(A 확인 전)", ph.locator("#go").is_disabled())
        shot(ph, "X11_cancel_ui_phone")
        pc.wait_for_timeout(1500)
        check("X11-7 콘솔 오류 없음 (휴대폰·PC)", not errs and not errs_pc, str((errs + errs_pc)[:3]))
    finally:
        p.close()


def x12_handoff_page_locked(br):
    """무적재 중 /handoff, /, /navigate 세 화면 동시에 — 콘솔 오류·가로 넘침 없음."""
    p = Pair("hold")
    try:
        p.order(); p.nav(cid(0xAC01))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "잠금")
        out = []
        for path, vp in (("/handoff", PHONE), ("/", PC), ("/navigate", PHONE), ("/", PHONE)):
            pg = br.new_page(viewport=vp); e = js_errors(pg)
            r = pg.goto(p.url(path)); pg.wait_for_timeout(2000)
            ov = pg.evaluate("document.documentElement.scrollWidth > window.innerWidth + 1")
            out.append((path, vp["width"], r.status, ov, e[:2]))
            shot(pg, f"X12{path.replace('/', '_') or '_root'}_{vp['width']}")
        check("X12-1 세 화면 200·콘솔 오류 없음", all(o[2] == 200 and not o[4] for o in out), str(out))
        observe("X12-2 가로 넘침 (path, 폭, 넘침)", str([(o[0], o[1], o[3]) for o in out]))
    finally:
        p.close()


def x13_soak(br):
    """3 회 반복: S1 → HOME (1회차만 물류 완료 — A MOCK 은 프로세스당 미션 1개). 매 경계에서 반대쪽 잠금/거절, 마지막에 잔여 잠금 없음."""
    p = Pair("arrive")
    try:
        ok_all = True
        mid = p.order()
        for k in range(3):
            for j, wp in enumerate(("S1", "HOME")):
                c = cid(0xAD00 + k * 16 + j)
                r = p.nav(c, wp=wp)
                if r.status_code != 200:
                    ok_all = False; check(f"X13-{k} {wp} 접수", False, r.text); break
                rr = p.run(mid, f"soak{k} {wp} 이동 중 물류")
                if rr.json().get("reason") != "owner_busy":
                    ok_all = False; check(f"X13-{k} {wp} 이동 중 물류 거절", False, rr.text)
                p.wait(lambda: cmd(p, c).get("state") == "ARRIVED", f"{wp} 도착", 20)
                p.wait(lambda: p.state()["nav"]["lock"] is None, "해제", 10)
            if k > 0:
                r = p.run(mid, f"soak{k} 완료된 미션 재실행")
                observe(f"X13-{k} 완료 뒤 같은 미션 재실행 (A MOCK 미션 1개)", r.text[:150])
                continue
            r = p.run(mid, f"soak{k} 물류")
            if r.json().get("outcome") != "accepted":
                ok_all = False; check(f"X13-{k} 물류 accepted", False, r.text); continue
            p.wait(lambda: p.ctx()["blocked_reason"] == "owner_busy", "owner_busy")
            rn = p.nav(cid(0xAD0F + k * 16), label=f"soak{k} 물류 중 무적재")
            if rn.json().get("reason") != "owner_busy":
                ok_all = False; check(f"X13-{k} 물류 중 무적재 거절", False, rn.text)
            if not drive_logistics(p, mid):
                ok_all = False; check(f"X13-{k} 물류 완료", False)
            p.wait(lambda: p.ctx()["blocked_reason"] is None, "해제", 15)
        check("X13 3회 반복 모든 경계 정상", ok_all)
        check("X13 끝난 뒤 잔여 잠금 없음", p.state()["nav"]["lock"] is None and p.ctx()["ready"] is True,
              f"lock={p.state()['nav']['lock']} ctx={json.dumps(p.ctx(), ensure_ascii=False)[:150]}")
    finally:
        p.close()


CASES = [x1_not_ready, x2_busy, x3_obstacle_full, x4_burst_diff_ids, x5_burst_same_id, x6_mixed_burst,
         x7_cancel_edges, x8_input_more, x9_e_restart_same_db, x10_a_restart_logistics, x11_ui_flow,
         x12_handoff_page_locked, x13_soak]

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
    (C.SHOTS / "responses_extra.json").write_text(json.dumps({"log": C.LOG, "observed": OBS}, ensure_ascii=False, indent=1),
                                                  encoding="utf-8")
    bad = [r for r in C.RESULTS if not r[1]]
    print(f"\n{len(C.RESULTS) - len(bad)}/{len(C.RESULTS)} PASS, 관찰 {len(OBS)}건  (MOCK — 실차·ROS·Nav2·SIM 미확인)")
    sys.exit(1 if bad else 0)
