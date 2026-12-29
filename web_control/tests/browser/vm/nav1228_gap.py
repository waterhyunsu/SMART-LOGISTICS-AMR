"""12/24 검토 반영 중 빠졌던 화면 안내 — 정지 원인 · 다른 작업 점유 · 적재로 not_ready · 위치 미확인 · 'G1 전달 완료'. 강의실 결합 MOCK.
화면이 받는 A 상태에 값을 넣어 확인한다 (A 규칙은 바꾸지 않음).   nav1228_gap.py <캡처 폴더>"""
import json
import os
import sys

from playwright.sync_api import sync_playwright

os.environ.setdefault("ALERT_SPEED", "1")
import nav1228_mentor as M
from nav1228_mentor import OUT, PC, Rig, a_state, check, page, text, wait
from nav1228_more import at, confirm, run


def inject(p, r, path, state=None, ctx=None, summ=None):
    """WS·HTTP 상태와 무적재 context·summary 에 값을 덮어쓴 뒤 다시 연다."""
    p.unroute_all()
    def ws(sock):
        srv = sock.connect_to_server()
        def down(m):
            f = json.loads(m); f["a_state"].update(state or {}); sock.send(json.dumps(f))
        srv.on_message(down)
    def http(route, up, key=None):
        res = route.fetch(); b = res.json(); (b[key] if key else b).update(up); route.fulfill(response=res, json=b)
    p.route_web_socket("**/ws", ws); p.route("**/api/state", lambda x: http(x, state or {}, "a_state"))
    if ctx: p.route("**/api/nav/context", lambda x: http(x, ctx))
    if summ: p.route("**/api/nav/summary", lambda x: http(x, summ))
    p.goto(r.url(path)); p.wait_for_timeout(2600)


def main(br):
    r = Rig()
    try:
        pc, nv, ph = page(br, r, "/", PC), page(br, r, "/navigate"), page(br, r, "/handoff"); body = lambda p: p.evaluate("document.body.innerText")
        r.e.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G1"}); r.e.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G2"}); wait(lambda: a_state(r).get("steps"), "주문", 10); pc.wait_for_timeout(2200)
        for code, ko in (("restart", "A 재시작"), ("readiness_lost", "로봇 위치·준비 신호 끊김"), ("result_timeout", "이동 결과 대기 시간 초과"), ("review_required", "관제 검토 필요"), ("new_code", "new_code")):
            inject(pc, r, "/", dict(recovery_required=True, recovery_reason=code)); t = body(pc); check(f"GAP-1 PC 정지 원인 표시: {code}", f"원인(A): {ko}" in t and "기록과 로봇 위치를 A가 잃었습니다" not in t)
        pc.screenshot(path=str(OUT / "GAP_reason.png")); inject(pc, r, "/", dict(recovery_required=True, recovery_reason=None)); check("GAP-1b 원인이 없는 옛 서버: 단정하지 않음", "예: 이동 목표 중단" in body(pc) and "원인(A)" not in body(pc))
        inject(pc, r, "/", dict(recovery_required=True, recovery_reason="restart", steps=[], current_goal=None, robot=None)); check("GAP-1c 기록까지 잃은 재시작: 기존 안내 유지", "기록과 로봇 위치를 A가 잃었습니다" in body(pc))
        inject(nv, r, "/navigate", dict(run_authorized=False), dict(ready=False, blocked_reason="owner_busy")); t = text(nv, "#where") + " | " + text(nv, "#lockline")
        check("GAP-2 다른 작업 점유: '물류 운행 중'이라 하지 않음, 인계 버튼 숨김, 이동 잠금", "다른 작업" in t and "물류 운행 중" not in t and not nv.locator("#tohandoff").is_visible() and nv.locator("#go").is_disabled(), t); nv.screenshot(path=str(OUT / "GAP_owner.png"))
        inject(nv, r, "/navigate", dict(run_authorized=True), dict(ready=False, blocked_reason="owner_busy")); check("GAP-2b 실제 물류 운행: 기존 안내 유지", "물류 운행 중" in text(nv, "#where") + text(nv, "#lockline") and nv.locator("#tohandoff").is_visible(), text(nv, "#where"))
        for nm, cg, w in (("짐", dict(known=True, loaded=True, unknown=False, slots=[1]), "적재함에 짐"), ("센서", dict(known=True, loaded=False, unknown=True, slots=[]), "적재함 상태 확인")):
            inject(nv, r, "/navigate", {}, dict(ready=False, blocked_reason="not_ready"), dict(cargo=cg, lock=None)); check(f"GAP-3 not_ready 이유가 {nm}이면 구체적으로 안내", w in text(nv, "#where") and nv.locator("#go").is_disabled(), text(nv, "#where") + " | " + text(nv, "#lockline"))
        inject(nv, r, "/navigate", {}, dict(ready=False, blocked_reason="not_ready"), dict(cargo=dict(known=True, loaded=True, unknown=False, slots=[1]), lock="nav_needs_approval")); check("GAP-3b 재승인 대기면 재승인 안내가 먼저", "재승인" in text(nv, "#where"), text(nv, "#where"))
        p2 = page(br, r, "/", PC); p2.evaluate("(() => { const s = structuredClone(S.snap.a_state); s.robot = null; draw(s); })()"); check("GAP-4 위치를 주던 A 가 잠시 빼면 '위치 미확인'", "위치 미확인" in text(p2, "#robot-text"), text(p2, "#robot-text"))
        run(r); seen = []
        for wp, kind in (("S1", "적재"), (None, None), (None, None)):
            wait(lambda: a_state(r).get("waiting_confirmation"), "도착", 60); a = a_state(r); st = next(x for x in a["steps"] if x["step_id"] == a["current_goal"]["step_id"]); r.sensor(a["bag_slots"]["target_slot"], st["kind"] == "PICKUP"); want = f"{st['waypoint_id']} {'적재' if st['kind'] == 'PICKUP' else '전달'} 완료"
            confirm(ph); wait(lambda: want in body(ph), want, 8); seen.append(want); ph.screenshot(path=str(OUT / "GAP_done.png"))
            check(f"GAP-5 인계 뒤 휴대폰 '{want}', 잘림 없음", not ph.evaluate("[...document.querySelectorAll('#say,#note,#where')].some((e) => e.scrollWidth > e.clientWidth + 1 || e.getBoundingClientRect().bottom > innerHeight)"), text(ph, "#say").replace("\n", " ") + " | " + text(ph, "#note"))
        check("GAP-6 화면 오류 없음", not (pc.errs + nv.errs + ph.errs + p2.errs), str((pc.errs + nv.errs + ph.errs + p2.errs)[:2]))
    finally:
        r.close()


if __name__ == "__main__":
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        try: main(br)
        except Exception as e: check("진행 중 오류", False, repr(e)[:300])
        br.close()
    ok = sum(1 for _, v in M.RES if v); print(f"{ok}/{len(M.RES)} PASS  (강의실 결합 MOCK — 실차 미연결)"); sys.exit(ok != len(M.RES))
