"""12/28 멘토링 반영 추가 시나리오 — 휴대폰 주문·하역 지연·무적재 화면을 끊김·재시작·동시 조작에서 확인. 강의실 결합 MOCK + 중계기.

실행 (저장소 루트, 지도 ~/maps/classroom_20261218_r01):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control:experiments/classroom_prep/operator \\
    python3 web_control/tests/browser/vm/nav1228_more.py <캡처 폴더> [head header watch pick timer cycle limit multi down size rand ...]
  head  A 재시작·물류 이동 뒤 큰 글씨에 옛 'S1 도착'이 남지 않음   pick  상태 조회가 잠깐 실패해도 고른 목적지 유지(버튼은 잠김)
  timer 미하역 알림 시간(A 기준)이 A·웹 끊김 뒤에도 이어짐      cycle 운행이 끝나고 새 운행이 열렸을 때 옛 주문 문구 없음, 두 번째 주문
  limit 한도(4건)째 주문의 응답 유실 → '같은 요청 확인' 가능          multi 휴대폰 2대·PC 동시 주문   down A·E 중단 중 주문
  header 끊김·A 중단·재시작 때 '주문 없음'이라고 단정하지 않음, '현재 위치 위치 미확인' 겹침 없음
  size  여러 화면 크기에서 버튼 잘림 없음                             rand  무작위 조작(시드 고정)
MOCK 결과만. 실차·공용 PC 없음.
"""
import os
import random
import subprocess
import sys
import time
from pathlib import Path

import httpx
from playwright.sync_api import sync_playwright

os.environ.setdefault("ALERT_SPEED", "10")   # A MOCK 알림 시계 10배 (30·60초 → 실제 3·6초)
import nav1228_mentor as M
from nav1228_mentor import ENV, OUT, PC, REPO, TOOLS, Rig, a_state, check, chip, jobs, page, po_open, text, wait


class Multi(Rig):
    """운행이 끝나면 새 운행이 열리는 A (--one-mission 없음)."""
    def start_a(self):
        self.ad = subprocess.Popen([sys.executable, str(Path(__file__).with_name("fast_alert_a.py")), "--database", str(self.d / "a.sqlite"),
                                    "--port", str(self.ap), "--scenario", self.scenario],
                                   cwd=REPO, env=ENV, stdout=open(self.d / "a.log", "a"), stderr=subprocess.STDOUT)
        c = httpx.Client(base_url=f"http://127.0.0.1:{self.ap}", trust_env=False, timeout=2)
        wait(lambda: c.get("/v1/state").status_code == 200, "A 기동")


def order(pg, a="S1", b="G1"):
    chip(pg, "po-pick", a); chip(pg, "po-drop", b); pg.locator("#po-btn").click()
    wait(lambda: "등록됨" in text(pg, "#po-msg"), "등록", 15)


def run(r):
    wait(lambda: a_state(r).get("steps"), "주문 반영", 10)
    assert r.e.post("/api/mission/run", json={"mission_id": a_state(r)["mission_id"]}).json().get("outcome") == "accepted"


def at(r, wp, t=60):
    wait(lambda: a_state(r).get("waiting_confirmation") and (a_state(r).get("current_goal") or {}).get("waypoint_id") == wp, f"{wp} 도착", t)
    return a_state(r)["bag_slots"]["target_slot"]


def confirm(pg):
    wait(lambda: pg.locator("#btn").is_enabled(), "확인 버튼", 15); pg.locator("#btn").click(); pg.wait_for_timeout(800)


def late(pg):
    """화면에 떠 있는 미하역 알림 단계 ('staff'·'control', 없으면 None). #76 배너 기준 — 휴대폰·PC 같은 요소."""
    el = pg.locator("#unloading-alert")
    return el.get_attribute("data-level") if el.is_visible() else None


def popup(pg):
    return pg.locator("#unload-popup").is_visible()


def to_g1(br, r):
    pg = page(br, r, "/handoff"); pc = page(br, r, "/", PC)
    order(pg); run(r); s = at(r, "S1"); r.sensor(s, True); confirm(pg); at(r, "G1")
    t0 = time.monotonic(); wait(lambda: late(pg) is not None, "지연 표시", 20)
    return pg, pc, s, t0


def head(br):
    r = Rig()
    try:
        pg = page(br, r, "/navigate")
        big = lambda: text(pg, "#where") + " | " + text(pg, "#say").replace("\n", " ")
        arrived = lambda w="S1": f"{w} 도착" in text(pg, "#where") or "도착했습니다" in text(pg, "#say")

        def go(w="S1"):
            pg.locator("#stops button", has_text=w).first.click(); wait(lambda: pg.locator("#go").is_enabled(), "버튼"); pg.locator("#go").click()
            seen = []
            end = time.monotonic() + 30
            while time.monotonic() < end and not arrived(w):
                seen.append(text(pg, "#where")); pg.wait_for_timeout(100)
            for _ in range(30):                       # 도착 뒤 3초 동안 다른 글씨로 깜빡이지 않는지
                seen.append("OK" if arrived(w) else "BAD " + big()); pg.wait_for_timeout(100)
            return [x for x in seen if x.startswith("BAD")]
        check("HEAD-1 S1 도착 뒤 '도착' 표시가 깜빡이지 않음", not (b := go()), str(b[:2]))
        r.stop_a(); pg.wait_for_timeout(2500); r.start_a(); wait(lambda: r.ctx().get("ready"), "A 재준비", 30); pg.wait_for_timeout(3000)
        check("HEAD-2 대기 중 A 재시작 → 큰 글씨에 'S1 도착' 없음", not arrived(), f"{text(pg, '#here')} / {big()}")
        check("HEAD-3 다시 S1 이동 → 'S1 도착'", not go() and arrived() and text(pg, "#here") == "S1", big())
        r.e.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G1"}); run(r); at(r, "S2"); pg.wait_for_timeout(2500)
        check("HEAD-4 물류로 S2 로 옮겨 간 뒤 'S1 도착' 없음", not arrived(), f"{text(pg, '#here')} / {big()}")
        r.stop_a(); r.start_a(); wait(lambda: a_state(r).get("recovery_required"), "복구", 15); pg.wait_for_timeout(3500)
        check("HEAD-5 물류 중 A 재시작 → 위치 미확인, 'S1 도착' 없음, 잠금", text(pg, "#here") == "위치 미확인" and not arrived() and pg.locator("#go").is_disabled(), big())
        pg.screenshot(path=str(OUT / "HEAD5.png")); check("HEAD-6 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


def header(br):
    """주문을 확인할 수 없을 때 휴대폰 머리줄이 '진행 중인 주문 없음'이라고 하지 않는지 + 위치 문구 겹침."""
    r = Rig()
    try:
        ph = page(br, r, "/handoff"); nv = page(br, r, "/navigate")
        o = lambda: text(ph, "#order")
        lab = lambda p, i: " ".join(p.locator(i).inner_text().split())
        check("HDR-1 주문 없음 (정상 연결) → '진행 중인 주문 없음'", o() == "진행 중인 주문 없음", o())
        check("HDR-2 평소 위치 문구 그대로", lab(ph, ".pohere") == "현재 위치 HOME" and lab(nv, "div.here") == "현재 위치 HOME", lab(ph, ".pohere") + " / " + lab(nv, "div.here"))
        ph.evaluate("(() => { const s = structuredClone(H.snap); s.a_state.robot = null; renderOrder(s, s.a_state, judgeHandoff(s, { wsConnected: true }), { where: ['move', '대기 중'] }); })()")
        check("HDR-3 위치 없음 → '로봇 위치 미확인'", lab(ph, ".pohere") == "로봇 위치 미확인", lab(ph, ".pohere"))
        r.e.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G1"}); wait(lambda: "주문 1건" in o(), "주문 표시")
        r.stop_a(); wait(lambda: "응답 없음" in text(ph, "#conn"), "A 중단", 25); ph.wait_for_timeout(500)
        check("HDR-4 A 응답 없음 → '주문 상태 미확인'", o() == "주문 상태 미확인", o())
        r.start_a(); wait(lambda: text(ph, "#conn") == "연결됨", "복구", 30)
        r2 = Rig()
        try:
            p2 = page(br, r2, "/handoff"); n2 = page(br, r2, "/navigate")
            r2.e.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G1"}); run(r2); at(r2, "S1")
            r2.stop_a(); r2.start_a(); wait(lambda: a_state(r2).get("recovery_required"), "재시작", 20); p2.wait_for_timeout(3000)
            check("HDR-5 운행 중 A 재시작 → '주문 상태 미확인' + '운행 멈춤'", text(p2, "#order") == "주문 상태 미확인" and "운행 멈춤" in text(p2, "#where"), text(p2, "#order") + " / " + text(p2, "#where"))
            check("HDR-6 무적재 화면도 '로봇 위치 미확인'", lab(n2, "div.here") == "로봇 위치 미확인", lab(n2, "div.here"))
            p2.screenshot(path=str(OUT / "HDR5_phone.png")); n2.screenshot(path=str(OUT / "HDR6_nav.png"))
            check("HDR-7 화면 오류 없음", not (p2.errs or n2.errs), str((p2.errs + n2.errs)[:2]))
        finally:
            r2.close()
        r.stop_e(); wait(lambda: "끊김" in text(ph, "#conn"), "웹 끊김", 20); ph.wait_for_timeout(500)
        check("HDR-8 웹 연결 끊김 → '진행 중인 주문 없음'이라고 하지 않음", "주문 없음" not in o(), o())
    finally:
        r.close()


def watch(br):
    """다른 기기의 이동을 처음 조회하는 동안 화면을 다시 그려도 오류가 없는지 (조회를 1.5초 늦춤)."""
    r = Rig("hold")
    try:
        a, b = page(br, r, "/navigate"), page(br, r, "/navigate")
        b.evaluate("(() => { const f = window.fetch; window.fetch = (u, o) => /nav\\/commands\\//.test(String(u)) ? new Promise((k) => setTimeout(k, 1500)).then(() => f(u, o)) : f(u, o); })()")
        a.locator("#stops button", has_text="G1").first.click(); wait(lambda: a.locator("#go").is_enabled(), "버튼"); a.locator("#go").click()
        seen = wait(lambda: b.evaluate("(() => { if (!P.watch || P.watch.r || P.watch.comm !== 'ok') return ''; render(); return document.getElementById('where').textContent + ' / 잠김 ' + document.getElementById('go').disabled; })()"), "첫 조회 중", 10)
        check("WATCH-1 첫 조회 중: 상태 확인 중 안내, 이동 버튼 잠김", "이동 상태 확인 중" in seen and "잠김 true" in seen, seen)
        wait(lambda: "G1" in text(b, "#where"), "다른 기기 이동 표시", 10); check("WATCH-2 조회가 끝나면 다른 기기의 이동으로 표시", "다른 기기" in text(b, "#where"), text(b, "#where"))
        check("WATCH-3 화면 오류 없음", not a.errs + b.errs, str((a.errs + b.errs)[:2]))
    finally:
        r.close()


def pick(br):
    r = Rig()
    try:
        pg = page(br, r, "/navigate"); pg.locator("#stops button", has_text="S1").first.click(); wait(lambda: pg.locator("#go").is_enabled(), "버튼")
        r.proxy(fail=["/v1/navigation/context"]); wait(lambda: pg.locator("#go").is_disabled(), "잠금", 8)
        pg.evaluate("document.getElementById('go').disabled=false; document.getElementById('go').click()"); pg.wait_for_timeout(1500)
        check("PICK-1 조회 실패 중에는 잠김, 강제로 눌러도 안 보냄", r.count("POST /v1/navigation/commands") == 0)
        r.proxy(); pg.wait_for_timeout(3500)
        check("PICK-2 돌아오면 고른 S1 그대로, 바로 누를 수 있음", pg.locator("#go").is_enabled() and "S1" in text(pg, "#go"), text(pg, "#go"))
        check("PICK-3 저절로 출발하지 않음", r.count("POST /v1/navigation/commands") == 0)
        check("PICK-4 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


def timer(br):
    """미하역 알림 시간은 A 가 센다 → 화면·연결이 끊겼다 돌아와도 이어진다 (시계 10배)."""
    r = Rig()
    try:
        pg, pc, s, t0 = to_g1(br, r)
        r.proxy(down=True); wait(lambda: late(pg) is None, "A 끊김 표시", 20)
        check("TIMER-1 A 가 끊긴 동안 옛 알림을 지시로 쓰지 않음 (배너·팝업 꺼짐)", late(pg) is None and not popup(pg), text(pg, "#where"))
        pg.wait_for_timeout(4000); r.proxy(); wait(lambda: late(pg) is not None, "복귀", 15); pc.wait_for_timeout(2200)
        check("TIMER-2 A 가 돌아오면 이어서 셈 (휴대폰)", late(pg) == "control", f"{late(pg)}")
        check("TIMER-3 PC 도 관제 지원 단계", late(pc) == "control" and popup(pc), text(pc, "#unloading-alert"))
        aid = a_state(r)["unloading_alert"]["alert_id"]; check("TIMER-4 두 화면의 알림이 A 알림과 같음 (alert_id)", all(p.locator("#unloading-alert").get_attribute("data-alert-id") == aid for p in (pg, pc)), aid[:8])
        r.sensor(s, None); pg.wait_for_timeout(2500); check("TIMER-5 센서 신호 없음 → 알림 대신 칸 확인 안내", late(pg) is None and pg.locator("#btn").is_disabled(), text(pg, "#where"))
        r.sensor(s, True); r.sensor(s, False); confirm(pg); pg.wait_for_timeout(2500)
        check("TIMER-6 하역 확인 뒤 휴대폰·PC 경고 없음", not any(late(p) or popup(p) for p in (pg, pc)), text(pg, "#where"))
        check("TIMER-7 화면 오류 없음", not pg.errs + pc.errs, str((pg.errs + pc.errs)[:2]))
    finally:
        r.close()


def cycle(br):
    r = Multi()
    try:
        pg = page(br, r, "/handoff"); ids = []
        for n, (a, b) in enumerate((("S1", "G1"), ("S2", "G2")), 1):
            order(pg, a, b); mid = a_state(r)["mission_id"]; ids.append(mid); run(r)
            s = at(r, a); r.sensor(s, True); confirm(pg); at(r, b); r.sensor(s, False); confirm(pg)
            wait(lambda: a_state(r)["mission_id"] != mid and not a_state(r).get("steps"), "새 운행", 60); wait(lambda: pg.locator("#porder").is_visible(), "주문 칸", 15)
            check(f"CYCLE-{n}a 운행 끝 → 새 운행에서 다시 주문 가능, 현재 위치 HOME", pg.locator("#po-open").is_enabled() and text(pg, "#po-here") == "HOME", text(pg, "#where"))
            check(f"CYCLE-{n}b 끝난 주문의 '등록됨 — 실행하면 출발' 문구가 남지 않음", "출발합니다" not in text(pg, "#po-msg"), text(pg, "#po-msg"))
        check("CYCLE-3 서로 다른 운행 2개, 주문 2건", len(set(ids)) == 2 and len(jobs(r)) == 2); check("CYCLE-4 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


def limit(br):
    r = Rig()
    try:
        for a, b in (("S1", "G1"), ("S2", "G2"), ("G1", "S1")):
            assert r.e.post("/api/job-requests", json={"pickup": a, "dropoff": b}).status_code == 201
        pg = page(br, r, "/handoff"); chip(pg, "po-pick", "S1"); chip(pg, "po-drop", "G2"); r.proxy(drop=["jobs"]); pg.locator("#po-btn").click()
        wait(lambda: "같은 요청 확인" in text(pg, "#po-btn"), "유실", 60); r.proxy(); pg.wait_for_timeout(3000)
        n = len(a_state(r)["steps"]) // 2
        check("LIMIT-1 A 에는 4건째가 접수됨", n == 4, f"{n}건")
        check("LIMIT-2 한도에 걸려도 '같은 요청 확인'은 누를 수 있음", pg.locator("#po-btn").is_visible() and pg.locator("#po-btn").is_enabled(), text(pg, "#po-msg"))
        if pg.locator("#po-btn").is_enabled():
            pg.locator("#po-btn").click(); pg.wait_for_timeout(4000)
        check("LIMIT-3 확인 뒤 주문은 그대로 4건, 요청 정리됨", len(a_state(r)["steps"]) == 8 and pg.evaluate("PO.intent") is None, text(pg, "#po-msg"))
        check("LIMIT-4 새 주문은 잠김 + 이유", pg.locator("#po-open").is_disabled() and "최대" in text(pg, "#po-msg"), text(pg, "#po-msg"))
        check("LIMIT-5 화면 오류 없음", not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


def multi(br):
    r = Rig()
    try:
        a, b, pc = page(br, r, "/handoff"), page(br, r, "/handoff"), page(br, r, "/", PC)
        for p, w in ((a, "G1"), (b, "G2")):
            chip(p, "po-pick", "S1"); chip(p, "po-drop", w)
        for p in (a, b, a, b):
            p.evaluate("document.getElementById('po-btn').click()")
        wait(lambda: "등록됨" in text(a, "#po-msg") and "등록됨" in text(b, "#po-msg"), "둘 다 등록", 15); a.wait_for_timeout(2500)
        check("MULTI-1 휴대폰 2대 동시 → 각 1건, 모두 2건", len(jobs(r)) == 2 and len(a_state(r)["steps"]) == 4, str(len(jobs(r))))
        check("MULTI-2 두 휴대폰 머리줄 모두 '주문 2건'", all("주문 2건" in text(p, "#order") for p in (a, b)), text(a, "#order") + " / " + text(b, "#order"))
        po_open(b); run(r); b.wait_for_timeout(2500)
        check("MULTI-3 고르는 중 PC 가 실행 → 두 휴대폰 모두 주문 칸 닫힘", not a.locator("#porder").is_visible() and not b.locator("#porder").is_visible())
        n = len(jobs(r)); b.evaluate("document.getElementById('po-btn').click()"); b.wait_for_timeout(1500)
        check("MULTI-4 화면 오류 없음", not a.errs + b.errs + pc.errs, f"숨은 버튼 강제 클릭: 주문 {n}→{len(jobs(r))} {(a.errs + b.errs + pc.errs)[:2]}")
    finally:
        r.close()


def down(br):
    r = Rig()
    try:
        pg = page(br, r, "/handoff"); po_open(pg); r.proxy(down=True); pg.evaluate("document.getElementById('po-btn').click()")
        wait(lambda: not pg.evaluate("PO.sending"), "응답", 60); m = pg.evaluate("PO.msg")
        check("DOWN-1 A 응답 없음 → 성공으로 말하지 않고 같은 요청 유지", pg.evaluate("!!PO.intent") and "등록됨" not in m, m)
        r.proxy(); wait(lambda: pg.locator("#po-btn").is_visible(), "주문 칸", 20); pg.wait_for_timeout(2500)
        if pg.evaluate("!!PO.intent"):
            pg.locator("#po-btn").click(); wait(lambda: not pg.evaluate("!!PO.intent"), "정리", 20)
        pg.wait_for_timeout(1500); check("DOWN-2 돌아온 뒤 확인 → 주문 1건", len(a_state(r)["steps"]) == 2 and len(jobs(r)) == 1, text(pg, "#po-msg"))
        r.stop_e(); po = pg.locator("#porder"); wait(lambda: not po.is_visible(), "잠금", 10); check("DOWN-3 웹 서버 중단 → 주문 칸 숨김", True, text(pg, "#where"))
        r.start_e(); wait(lambda: po.is_visible(), "재연결", 25); order(pg, "S2", "G2"); pg.wait_for_timeout(1500)
        check("DOWN-4 새 E DB 로 다시 떠도 이어서 주문 가능 (A 2건)", len(a_state(r)["steps"]) == 4)
        pg.evaluate("sessionStorage.setItem(PO.key, '{깨진 값')"); pg.reload(); pg.wait_for_timeout(2500)
        check("DOWN-5 저장값이 깨져도 화면 정상", po.is_visible() and not pg.errs, str(pg.errs[:2]))
    finally:
        r.close()


def size(br):
    r = Rig()
    FIT = """() => [...document.querySelectorAll('main button, main .pomsg, main .sub, main .pohere, #where')].filter(e => e.offsetParent && e.textContent.trim())
      .filter(e => { const b = e.getBoundingClientRect(); return b.top < document.querySelector('header').getBoundingClientRect().bottom - 1 || b.bottom > innerHeight + 1 || b.right > innerWidth + 1; }).map(e => e.id || e.className)"""
    try:
        r.e.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G1"})
        for w, h in ((640, 360), (667, 375), (780, 360), (844, 390), (915, 412)):
            pg = page(br, r, "/handoff", dict(width=w, height=h)); po_open(pg); chip(pg, "po-pick", "G2"); chip(pg, "po-drop", "G2"); pg.wait_for_timeout(300)
            bad = pg.evaluate(FIT); pg.screenshot(path=str(OUT / f"SIZE_{w}x{h}.png")); check(f"SIZE {w}×{h} 펼침 + 주문 1건 + 경고 문구 잘림 없음", not bad, str(bad)); pg.context.close()
        # 알림음 버튼(#77)이 들어간 머리줄, 알림 팝업·배너가 떠도 잘리지 않는지
        run(r); s = at(r, "S1"); r.sensor(s, True)
        pg = page(br, r, "/handoff"); confirm(pg); at(r, "G1"); wait(lambda: late(pg) == "control", "관제 단계", 20); pg.context.close()
        OVER = """(q) => [...document.querySelectorAll(q)].filter(e => e.getClientRects().length && e.textContent.trim() + e.id).filter(e => { const b = e.getBoundingClientRect();
          return b.left < -1 || b.top < -1 || b.right > innerWidth + 1 || b.bottom > innerHeight + 1 || e.scrollWidth > e.clientWidth + 1; }).map(e => e.id || e.className)"""
        for w, h in ((640, 360), (667, 375), (780, 360), (844, 390), (915, 412)):
            pg = page(br, r, "/handoff", dict(width=w, height=h)); wait(lambda: popup(pg), "팝업", 10); pg.screenshot(path=str(OUT / f"ALERT_{w}x{h}_popup.png"))
            bad = pg.evaluate(OVER, "header > *, #unload-title, #unload-info, #unload-popup button"); pg.locator(".unload-close").click(); pg.wait_for_timeout(300)
            bad += pg.evaluate(OVER, "header > *, #unloading-alert, #btn, #note, #say"); pg.screenshot(path=str(OUT / f"ALERT_{w}x{h}_banner.png"))
            bad += pg.evaluate("[...document.querySelectorAll('header .title, header .conn, header .order')].filter((e) => e.offsetHeight > 1.8 * parseFloat(getComputedStyle(e).fontSize)).map((e) => e.className + ' 두 줄')")
            check(f"SIZE {w}×{h} 알림 팝업·배너·머리줄 잘림 없음", not bad and late(pg) == "control" and not popup(pg), str(bad)); pg.context.close()
    finally:
        r.close()


def rand(br, seed=1228, secs=55):
    r = Rig(); g = random.Random(seed); bad = []; acts = []
    try:
        ph, pc = page(br, r, "/handoff"), page(br, r, "/", PC)

        def click(sel):
            if ph.locator(sel).is_visible() and ph.locator(sel).is_enabled():
                ph.locator(sel).click(timeout=2000)
        def tog(v):
            r.sensor(g.choice((1, 2)), v)
        def fix():
            a = a_state(r); b = a.get("bag_slots") or {}; t = b.get("target_slot")
            k = next((x["kind"] for x in a.get("steps", []) if x["step_id"] == (a.get("current_goal") or {}).get("step_id")), None)
            for i in (1, 2):
                r.sensor(i, (k == "PICKUP") if i == t and a.get("waiting_confirmation") else (b.get("jobs") or [None, None])[i - 1] is not None)
        A = [("주문", lambda: (click("#po-open"), ph.wait_for_timeout(150), click("#po-btn"))), ("실행", lambda: pc.locator("#run-btn").is_enabled() and pc.locator("#run-btn").click()),
             ("칸 맞춤", fix), ("칸 맞춤", fix), ("확인", lambda: click("#btn")), ("확인", lambda: click("#btn")), ("칸 감지", lambda: tog(True)), ("칸 없음", lambda: tog(None)),
             ("새로고침", lambda: ph.reload()), ("A 끊김", lambda: (r.proxy(down=True), time.sleep(2), r.proxy())), ("지점", lambda: click("#po-drop button:nth-child(3)"))]
        end = time.monotonic() + secs
        while time.monotonic() < end:
            n, f = g.choice(A); acts.append(n)
            try:
                f()
            except Exception as e:
                if "Timeout" not in repr(e):
                    bad.append((len(acts), n, repr(e)[:120]))
            ph.wait_for_timeout(700)
            v = ph.evaluate("""() => { const vis = (q) => { const e = document.querySelector(q); return !!e && e.getClientRects().length > 0; }, a = H.snap?.a_state || {};
              return { po: vis('#porder'), btn: vis('#btn') && !document.querySelector('#btn').disabled, run: !!a.run_authorized, rec: !!a.recovery_required,
                al: vis('#unload-popup'), late: vis('#unloading-alert'), wait: !!a.waiting_confirmation }; }""")
            if v["po"] and (v["run"] or v["rec"]): bad.append((len(acts), n, "운행·복구 중 주문 칸", v))
            if (v["al"] and not v["late"]) or (v["late"] and not v["wait"]): bad.append((len(acts), n, "지연 경고 상태 불일치", v))
        js = jobs(r); st = {x["job_id"] for x in a_state(r).get("steps", [])}
        ok = {x["job_id"] for x in js if x["status"] == "ACCEPTED"}
        check(f"RAND 시드 {seed}, {len(acts)}단계: 화면 규칙 위반 0", not bad, str(bad[:3])); check("RAND A 주문 = E 수락 기록 (중복·유실 없음)", ok <= st and len(js) == len({x["job_id"] for x in js}), f"A {len(st)} / E {len(ok)}")
        check("RAND 화면 오류 없음", not ph.errs + pc.errs, str((ph.errs + pc.errs)[:2]))
    finally:
        r.close()


CASES = dict(head=head, header=header, watch=watch, pick=pick, timer=timer, cycle=cycle, limit=limit, multi=multi, down=down, size=size, rand=rand)
if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch(args=["--autoplay-policy=no-user-gesture-required"])
        for k in (sys.argv[2:] or CASES):
            try:
                rand(br, int(k[4:])) if k.startswith("rand") and k[4:] else CASES[k](br)
            except Exception as e:
                check(f"{k} 진행 중 오류", False, repr(e)[:300])
        br.close()
    ok = sum(1 for _, v in M.RES if v)
    print(f"{ok}/{len(M.RES)} PASS  (강의실 결합 MOCK + 중계기 — 실차 미연결)")
    sys.exit(0 if ok == len(M.RES) else 1)
