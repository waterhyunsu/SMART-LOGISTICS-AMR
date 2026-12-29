"""12/28 추가 시나리오 2 — 가방 2개·동시 확인·응답 유실·경고 중 새로고침·무적재 이동과 주문 겹침·지도 변경·세로 화면. 강의실 결합 MOCK + 중계기.

실행 (저장소 루트, 지도 ~/maps/classroom_20261218_r01):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control:experiments/classroom_prep/operator \\
    python3 web_control/tests/browser/vm/nav1228_more2.py <캡처 폴더> [two both lost reload mix back map reappr slow tall]
MOCK 결과만. 실차·공용 PC 없음.
"""
import json
import os
import sys
import time

from playwright.sync_api import sync_playwright

os.environ.setdefault("ALERT_SPEED", "10")
import nav1228_mentor as M
from nav1228_mentor import OUT, PC, Rig, a_state, check, chip, jobs, page, po_open, text, wait
from nav1228_more import at, confirm, late, order, popup, run, to_g1


def errs(name, *pgs):
    e = [x for p in pgs for x in p.errs]
    check(f"{name} 화면 오류 없음", not e, str(e[:2]))


def goal(r):
    a = a_state(r); g = a.get("current_goal") or {}
    return next((s for s in a.get("steps", []) if s["step_id"] == g.get("step_id")), None) if a.get("waiting_confirmation") else None


def two(br):
    """주문 2건, 가방 2개: 멈출 때마다 안내 칸·지연 칸이 A 의 대상 칸과 같은지."""
    r = Rig()
    try:
        pg, pc = page(br, r, "/handoff"), page(br, r, "/", PC)
        order(pg, "S1", "G1"); order(pg, "S2", "G2"); run(r); seen, bad, both = [], [], False
        for _ in range(4):
            s = wait(lambda: goal(r), "도착", 60); slot = a_state(r)["bag_slots"]["target_slot"]; pg.wait_for_timeout(4800)
            w, say, att = text(pg, "#where"), text(pg, "#say"), text(pc, "#unloading-alert") if late(pc) else ""
            seen.append((s["kind"], s["waypoint_id"], slot)); both |= all(a_state(r)["bag_slots"]["occupied"])
            if s["waypoint_id"] not in w or f"{slot}번 칸" not in say: bad.append(("안내", w, say, slot))
            if (s["kind"] == "DROPOFF") != (late(pg) is not None) or (s["kind"] == "DROPOFF") != (f"{slot}번 칸" in att and s["waypoint_id"] in att): bad.append(("지연", w, att, slot))
            r.sensor(slot, s["kind"] == "PICKUP"); confirm(pg); wait(lambda: (goal(r) or {}).get("step_id") != s["step_id"], "다음", 20)
        check("TWO-1 가방 2개 운반: 안내 칸·지연 칸이 모두 맞음", not bad, str(bad[:2])); check("TWO-2 두 칸이 동시에 찬 적 있음 (시험이 뜻있음)", both, str(seen))
        pg.wait_for_timeout(1500); check("TWO-3 끝난 뒤 지연 경고 없음", late(pg) is None, text(pg, "#where")); errs("TWO-4", pg, pc)
    finally:
        r.close()


def both(br):
    """휴대폰·PC 가 같은 순간 확인."""
    r = Rig()
    try:
        pg, pc = page(br, r, "/handoff"), page(br, r, "/", PC); order(pg); run(r); r.sensor(at(r, "S1"), True)
        pcb = pc.locator("button", has_text="적재 확인").first
        wait(lambda: pg.locator("#btn").is_enabled() and pcb.is_enabled(), "두 화면 버튼", 15)
        el = pcb.element_handle(); pg.evaluate("document.getElementById('btn').click()"); el.evaluate("e => e.click()"); pg.evaluate("document.getElementById('btn').click()")
        at(r, "G1"); hs = r.e.get("/api/state").json()["handoffs"]
        check("BOTH-1 동시 확인 → 적재 1번만 처리, G1 로 진행", len({h["step_id"] for h in hs}) == 1 and sum(s["status"] == "completed" for s in a_state(r)["steps"]) == 1, str([(h["status"]) for h in hs]))
        pg.wait_for_timeout(1500); check("BOTH-2 두 화면 모두 G1 하역 안내", "G1" in text(pg, "#where") and pg.locator("#btn").is_disabled(), text(pg, "#where")); errs("BOTH-3", pg, pc)
    finally:
        r.close()


def lost(br):
    """PC 실행·휴대폰 확인의 응답 유실."""
    r = Rig()
    try:
        pg, pc = page(br, r, "/handoff"), page(br, r, "/", PC); order(pg); wait(lambda: pc.locator("#run-btn").is_enabled(), "실행", 15)
        r.proxy(drop=["run"]); pc.locator("#run-btn").click(); at(r, "S1"); r.proxy(); pc.wait_for_timeout(9000)
        check("LOST-1 실행 응답 유실 → A 는 1번 실행, PC 는 '승인됨'으로 맞춰짐", a_state(r)["run_authorized"] and not pc.locator("#run-btn").is_enabled(), text(pc, "#run-btn"))
        s = a_state(r)["bag_slots"]["target_slot"]; r.sensor(s, True); wait(lambda: pg.locator("#btn").is_enabled(), "확인", 15)
        r.proxy(drop=["handoff"]); pg.locator("#btn").click(); pg.wait_for_timeout(5000); r.proxy()
        at(r, "G1"); pg.wait_for_timeout(12000)
        check("LOST-2 적재 확인 응답 유실 → 다음 G1 하역 안내로 이어짐", "G1" in text(pg, "#where"), text(pg, "#where") + " / " + text(pg, "#btn"))
        r.sensor(s, False); confirm(pg); wait(lambda: a_state(r)["mission_status"] in ("returning_home", "completed"), "복귀", 20)
        check("LOST-3 하역까지 끝나고 인계 기록 중복 없음", len({h["step_id"] for h in r.e.get("/api/state").json()["handoffs"]}) == 2); errs("LOST-4", pg, pc)
    finally:
        r.close()


def reload(br):
    """하역 지연 중 새로고침·E 재시작·늦게 연 화면."""
    r = Rig()
    try:
        pg, pc, s, _ = to_g1(br, r); pg.reload(); pg.wait_for_timeout(2000)
        check("RELOAD-1 새로고침 직후 화면·잠금 정상", "G1 도착" in text(pg, "#where") and pg.locator("#btn").is_disabled(), text(pg, "#where"))
        check("RELOAD-2 새로고침해도 알림 시간이 이어짐 (A 가 셈)", late(pg) is not None and popup(pg), f"{late(pg)} {text(pg, '#where')}")
        r.stop_e(); wait(lambda: "연결 끊김" in text(pg, "#where"), "끊김", 12)
        check("RELOAD-3 웹 서버가 꺼지면 경고 대신 연결 끊김, 배너·팝업 꺼짐", late(pg) is None and not popup(pg))
        r.start_e(); wait(lambda: late(pg) == "control", "이어서", 25); check("RELOAD-4 웹 서버 재시작 뒤 이어서 관제 단계", True, text(pg, "#unloading-alert"))
        lt = page(br, r, "/handoff"); lt.wait_for_timeout(3500); check("RELOAD-5 늦게 연 다른 휴대폰도 경고", late(lt) == "control", text(lt, "#unloading-alert"))
        r.sensor(s, False); lt.wait_for_timeout(2500); check("RELOAD-6 가방을 빼면 세 화면 모두 해제", not any(late(p) or popup(p) for p in (pg, lt, pc)))
        errs("RELOAD-7", pg, pc, lt)
    finally:
        r.close()


def mix(br):
    """무적재 이동과 주문·실행이 겹칠 때."""
    r = Rig("hold")
    try:
        pg, pc = page(br, r, "/handoff"), page(br, r, "/", PC); order(pg); fr = pg.frame_locator("#navframe")
        pg.locator("#navgo").click(); fr.locator("#stops button", has_text="S2").first.click(); wait(lambda: fr.locator("#go").is_enabled(), "이동", 15); fr.locator("#go").click()
        wait(lambda: r.ctx().get("active_command_id"), "이동 시작", 15); pg.wait_for_timeout(2500)
        check("MIX-1 무적재 이동 중 주문 칸 숨김, 이동 화면 유지", not pg.locator("#porder").is_visible() and pg.locator("#navframe").is_visible())
        out = r.e.post("/api/mission/run", json={"mission_id": a_state(r)["mission_id"]}); pc.wait_for_timeout(1500)
        check("MIX-2 이동 중 물류 실행 요청은 수락되지 않음", not a_state(r)["run_authorized"], out.text[:140]); check("MIX-3 PC 실행 버튼 잠김", not pc.locator("#run-btn").is_enabled(), text(pc, "#run-btn"))
        wait(lambda: fr.locator("#cancel").is_visible() and fr.locator("#cancel").is_enabled(), "취소", 10); fr.locator("#cancel").click(); wait(lambda: not r.ctx().get("active_command_id"), "취소됨", 20); pg.wait_for_timeout(2500)
        w = fr.locator("#where").inner_text(); check("MIX-4 취소 뒤 도착이라고 하지 않음", "도착" not in w, w)
        fr.locator("#back").click(); pg.wait_for_timeout(1500); check("MIX-5 인계 화면으로 돌아오면 주문 1건 그대로", "주문 1건" in text(pg, "#order"), text(pg, "#order") + " / 위치 " + (text(pg, "#po-here") if pg.locator("#po-here").is_visible() else "-"))
        pg.screenshot(path=str(OUT / "MIX5.png")); errs("MIX-6", pg, pc)
    finally:
        r.close()


def back(br):
    """무적재 이동 화면에서 돌아온 직후 주문 칸이 바로 보이는지 (늦게 나타나면 버튼 위치가 밀림)."""
    r = Rig()
    try:
        pg = page(br, r, "/handoff"); gaps = []
        for i in range(10):
            pg.locator("#navgo").click(); pg.wait_for_timeout(300 + 170 * i)
            gaps.append(pg.evaluate("""() => new Promise((ok) => { const t = performance.now(), f = () => document.querySelector('#porder').offsetParent
              || performance.now() - t > 4000 ? ok(Math.round(performance.now() - t)) : setTimeout(f, 10); window.navClose(); f(); })"""))
        check("BACK-1 돌아온 직후 주문 칸이 바로 보임 (10번 모두 0.1초 안)", max(gaps) < 100, f"걸린 시간(ms) {gaps}"); errs("BACK-2", pg)
    finally:
        r.close()


def map_(br):
    """조회가 끊긴 사이 지도 버전이 바뀌면 고른 목적지를 지운다 (고침 3의 안전 조건)."""
    r = Rig()
    try:
        pg = page(br, r, "/navigate"); pg.locator("#stops button", has_text="S1").first.click(); wait(lambda: pg.locator("#go").is_enabled(), "버튼"); m = {"v": "down"}

        def h(route):
            if m["v"] == "down":
                return route.fulfill(status=503, content_type="application/json", body='{"error":"unavailable"}')
            b = route.fetch().json(); b["map_revision"] = "other-map"; route.fulfill(status=200, content_type="application/json", body=json.dumps(b))
        pg.route("**/api/nav/context", h); wait(lambda: pg.locator("#go").is_disabled(), "잠금", 8); m["v"] = "new"; pg.wait_for_timeout(3500)
        check("MAP-1 끊긴 사이 지도 버전이 바뀌면 선택을 지움", pg.evaluate("P.pick") is None and pg.locator("#go").is_disabled(), text(pg, "#go")); errs("MAP-2", pg); pg.close()
    finally:
        r.close()


def reappr(br):
    """재승인 대기(handoff_requires_run)와 미하역 알림: 재승인 안내가 먼저. E MOCK 에 재승인 상태가 없어 화면이 받는 A 상태에 넣어 확인."""
    r = Rig()
    try:
        pg, pc, s, _ = to_g1(br, r)
        for keep in (False, True):          # A 는 재승인 대기 때 알림을 주지 않는다(False). 알림이 남아 와도(True) 재승인이 먼저여야 한다
            def ws(sock, keep=keep):
                srv = sock.connect_to_server()

                def down(m):
                    f = json.loads(m); a = f.get("a_state") or {}
                    a.update(handoff_requires_run=True, run_authorized=False)
                    if not keep:
                        a.pop("unloading_alert", None)
                    sock.send(json.dumps(f))
                srv.on_message(down)
            for p, path in ((pg, "/handoff"), (pc, "/")):
                p.route_web_socket("**/ws", ws); p.goto(r.url(path)); p.wait_for_timeout(2500)
            n = f"REAPPR-{'2 (알림이 같이 와도)' if keep else '1'}"; pg.screenshot(path=str(OUT / f"REAPPR_{int(keep)}_phone.png")); pc.screenshot(path=str(OUT / f"REAPPR_{int(keep)}_pc.png"))
            check(f"{n} 휴대폰: 재승인 안내, 버튼 잠김, 알림 없음", "재승인" in text(pg, "#where") + text(pg, "#say") + text(pg, "#note") + text(pg, "#btn") and pg.locator("#btn").is_disabled()
                  and late(pg) is None and not popup(pg), text(pg, "#where") + " | " + text(pg, "#say").replace("\n", " "))
            att = text(pc, "#attention") if pc.locator("#attention").is_visible() else ""
            check(f"{n} PC: 하역 지연 대신 재승인 안내", late(pc) is None and not popup(pc), att)
        errs("REAPPR-3", pg, pc)
    finally:
        r.close()


def slow(br):
    """인계 결과가 오래(10초) 안 오면 '확인 중' 대신 '서버 확인이 필요합니다' — 버튼은 계속 잠김, 결과가 오면 정상 진행."""
    r = Rig()
    try:
        pg = page(br, r, "/handoff"); order(pg); run(r); s = at(r, "S1"); r.sensor(s, True); wait(lambda: pg.locator("#btn").is_enabled(), "확인", 15); held = []
        pg.route("**/api/handoffs", lambda route: held.append(route)); pg.locator("#btn").click(); pg.wait_for_timeout(6000)
        check("SLOW-1 6초까지는 '확인 중'", text(pg, "#btn").strip() == "확인 중" and pg.locator("#btn").is_disabled(), text(pg, "#btn"))
        pg.wait_for_timeout(7000); pg.screenshot(path=str(OUT / "SLOW.png")); msg = text(pg, "#btn") + " / " + text(pg, "#note")
        check("SLOW-2 10초가 지나면 '서버 확인이 필요합니다', 버튼 잠김", "서버 확인이 필요합니다" in msg and pg.locator("#btn").is_disabled(), msg)
        pg.evaluate("for (let i=0;i<5;i++) document.getElementById('btn').click()"); pg.wait_for_timeout(500); check("SLOW-3 그동안 눌러도 요청은 1번", len(held) == 1, str(len(held)))
        check("SLOW-4 버튼·문구 잘림 없음 (780×360)", pg.evaluate("['btn','note'].every((i) => { const e = document.getElementById(i); return e.getBoundingClientRect().bottom <= innerHeight && e.scrollWidth <= e.clientWidth + 1; })"))
        held[0].continue_(); at(r, "G1"); pg.wait_for_timeout(2500); m = text(pg, "#where") + " / " + text(pg, "#btn")
        check("SLOW-5 결과가 오면 문구가 사라지고 G1 하역 안내로 진행", "G1" in m and "서버 확인" not in m + text(pg, "#note"), m)
        pg.unroute("**/api/handoffs"); r.sensor(s, False); wait(lambda: pg.locator("#btn").is_enabled(), "하역 확인", 10); held.clear()
        pg.route("**/api/handoffs", lambda route: held.append(route)); pg.locator("#btn").click(); pg.wait_for_timeout(2500)
        check("SLOW-6 다음 확인은 다시 '확인 중'부터 (시간을 이어 쓰지 않음)", text(pg, "#btn").strip() == "확인 중", text(pg, "#btn")); held[0].continue_(); pg.wait_for_timeout(1500)
        check("SLOW-7 인계 기록 2건 (중복 없음)", len(r.e.get("/api/state").json()["handoffs"]) == 2); errs("SLOW-8", pg)
    finally:
        r.close()


def tall(br):
    """세로로 든 휴대폰: 주문·경고가 스크롤해서 모두 보이고 옆으로 넘치지 않음."""
    r = Rig()
    try:
        for w, h in ((360, 780), (412, 915)):
            pg = page(br, r, "/handoff", dict(width=w, height=h)); po_open(pg); pg.wait_for_timeout(300)
            over = pg.evaluate("document.documentElement.scrollWidth > innerWidth"); pg.locator("#po-btn").scroll_into_view_if_needed()
            check(f"TALL {w}×{h} 옆으로 넘치지 않고 주문 버튼을 누를 수 있음", not over and pg.locator("#po-btn").is_visible()); pg.screenshot(path=str(OUT / f"TALL_{w}.png"), full_page=True)
            pg.locator("#po-btn").click(timeout=3000); wait(lambda: "등록됨" in text(pg, "#po-msg"), "등록", 10); errs(f"TALL {w}", pg); pg.context.close()
    finally:
        r.close()


CASES = {"two": two, "both": both, "lost": lost, "reload": reload, "mix": mix, "back": back, "map": map_, "reappr": reappr, "slow": slow, "tall": tall}
if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch(args=["--autoplay-policy=no-user-gesture-required"])
        for k in (sys.argv[2:] or CASES):
            try:
                CASES[k](br)
            except Exception as e:
                check(f"{k} 진행 중 오류", False, repr(e)[:300])
        br.close()
    ok = sum(1 for _, v in M.RES if v)
    print(f"{ok}/{len(M.RES)} PASS  (강의실 결합 MOCK + 중계기 — 실차 미연결)")
    sys.exit(0 if ok == len(M.RES) else 1)
