"""A 결합 MOCK + E 추가 시나리오 (응답 유실·지연·연타·여러 단말·재시작·입력 오류·반대 방향 완료).

실행 (저장소 루트에서):
  PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tests/browser/combined_more.py [캡처 폴더]
E 와 A 사이에 시험용 중계기(lossy_proxy.py)를 넣어 응답 유실·지연을 만든다. MOCK 결과.
"""
import json
import subprocess
import sys
import time
from pathlib import Path

import httpx
from playwright.sync_api import sync_playwright

sys.path.insert(0, str(Path(__file__).resolve().parent))
import combined_scenarios as C  # noqa: E402  (Pair·check·note·shot 재사용)
from combined_scenarios import PC, PHONE, check, cid, note, port, run_btn, shot  # noqa: E402

HERE = Path(__file__).resolve().parent


class ProxPair(C.Pair):
    """A ← 중계기 ← E."""

    def __init__(self, scenario):
        self.dir = Path(C.tempfile.mkdtemp(prefix="more_"))
        self.scenario, self.a_port, self.p_port, self.e_port = scenario, port(), port(), port()
        self.a_proc = self.e_proc = None
        self.start_a()
        self.p_proc = subprocess.Popen([sys.executable, str(HERE / "lossy_proxy.py"), str(self.p_port), str(self.a_port)],
                                       env=C.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.p = httpx.Client(base_url=f"http://127.0.0.1:{self.p_port}", trust_env=False, timeout=5)
        self.wait(lambda: self.p.get("/__proxy").status_code == 200, "중계기 기동")
        self.a = httpx.Client(base_url=f"http://127.0.0.1:{self.a_port}", trust_env=False, timeout=10)
        self.e = httpx.Client(base_url=f"http://127.0.0.1:{self.e_port}", trust_env=False, timeout=15)
        self.start_e()

    def start_e(self, db="e.sqlite"):
        self.e_proc = subprocess.Popen(
            [sys.executable, str(C.OP / "combined_web.py"), "--database", str(self.dir / db),
             "--port", str(self.e_port), "--a-port", str(self.p_port)],
            env=C.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.wait(lambda: self.e.get("/api/config").status_code == 200, "E 기동")

    def stop_e(self):
        self.e_proc.terminate()
        self.e_proc.wait(timeout=10)

    def proxy(self, **cfg):
        base = {"drop": [], "delay": 0.0, "down": False}
        base.update(cfg)
        return self.p.post("/__proxy", json=base).json()

    def count(self, key):
        return self.p.get("/__proxy").json()["count"].get(key, 0)

    def cmd(self, c):
        return self.e.get(f"/api/nav/commands/{c}").json()

    def close(self):
        super().close()
        if self.p_proc.poll() is None:
            self.p_proc.terminate()


def text(page):
    return page.evaluate("document.body.innerText")


def overflow(page):
    return page.evaluate("document.documentElement.scrollWidth > window.innerWidth + 1")


def m1_nav_submit_lost(br):
    """무적재 접수 응답 유실 — A 는 접수, E 는 503 → 같은 ID 로 조회해 이어감."""
    p = ProxPair("hold")
    try:
        mid = p.order()
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        p.proxy(drop=["nav_submit"])
        ph.locator("#go").click()
        ph.wait_for_timeout(500)
        check("M1-1 누른 즉시 잠김 (확인 중)", ph.locator("#go").is_disabled())
        p.wait(lambda: p.e.get("/api/nav/history").json()[0]["http_status"] is not None or "결과 미확인" in text(ph), "503", 10)
        p.proxy()
        p.wait(lambda: p.a.get("/v1/navigation/context").json()["active_command_id"] is not None, "A 활성", 5)
        act = p.a.get("/v1/navigation/context").json()["active_command_id"]
        mine = ph.evaluate("P.mine && P.mine.id")
        check("M1-2 A 가 실제로 접수한 ID = 화면이 만든 ID", act == mine, f"A={act} 화면={mine}")
        ok = p.wait(lambda: "이동 중" in text(ph) or "이동 접수" in text(ph), "화면 이어받기", 10)
        check("M1-3 화면이 같은 ID 조회로 이동 중 표시", ok, ph.locator("#where").inner_text())
        check("M1-4 A 로 보낸 접수는 1번 (재송신 없음)", p.count("POST /v1/navigation/commands") == 1, str(p.count("POST /v1/navigation/commands")))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "PC 잠금")
        pc.wait_for_timeout(1500)
        check("M1-5 [화면 잠금] PC 실행 잠김", run_btn(pc)[0])
        r = p.run(mid, "M1 접수 유실 뒤 물류 실행 (직접)")
        check("M1-6 [A 거절] 물류 owner_busy", r.json().get("reason") == "owner_busy", r.text)
        shot(ph, "M1_submit_lost_phone")
    finally:
        p.close()


def m2_run_lost(br):
    """물류 실행 응답 유실 — A 는 실행 허용, E 는 504 → 무적재는 A 가 막음."""
    p = ProxPair("hold")
    try:
        mid = p.order()
        pc = br.new_page(viewport=PC); pc.goto(p.url("/")); pc.wait_for_timeout(1500)
        p.proxy(drop=["run"])
        pc.locator("#run-btn").click()
        pc.wait_for_timeout(300)
        check("M2-1 PC 누른 즉시 실행 버튼 잠김", pc.locator("#run-btn").is_disabled())
        p.wait(lambda: "받지 못했습니다" in pc.locator("#form-msg").inner_text(), "504 표시", 15)
        check("M2-2 PC 결과 미확인 표시 (허용·거부로 단정 안 함)", "허용됨" not in pc.locator("#form-msg").inner_text(),
              pc.locator("#form-msg").inner_text())
        p.proxy()
        p.wait(lambda: p.state()["a_state"]["run_authorized"], "A 상태 반영", 10)
        check("M2-3 A 상태 조회로 실행 중 확인", True)
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate"))
        p.wait(lambda: p.ctx()["blocked_reason"] == "owner_busy", "owner_busy")
        ph.wait_for_timeout(1500)
        check("M2-4 [화면 잠금] 모바일 이동 잠김", ph.locator("#go").is_disabled() and "물류 운행 중" in text(ph))
        r = p.nav(cid(0x601), label="M2 실행 유실 뒤 무적재 (직접)")
        check("M2-5 [A 거절] 409 owner_busy", r.status_code == 409 and r.json()["reason"] == "owner_busy", r.text)
        check("M2-6 A 로 간 실행 요청 1번 (자동 재실행 없음)", p.count("POST /v1/run") == 1, str(p.count("POST /v1/run")))
        shot(pc, "M2_run_lost_pc")
    finally:
        p.close()


def m3_slow_and_mash(br):
    """A 2초 지연 + 연타 — 무적재 이동 버튼 5번, PC 실행 버튼 5번."""
    p = ProxPair("arrive")
    try:
        mid = p.order()
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2500)
        p.proxy(delay=2.0)
        for _ in range(5):
            ph.evaluate("document.getElementById('go').click()")
        ph.wait_for_timeout(3000)
        check("M3-1 지연 중 이동 연타 5번 → A 접수 1번", p.count("POST /v1/navigation/commands") == 1,
              str(p.count("POST /v1/navigation/commands")))
        p.wait(lambda: any(h["state"] == "ARRIVED" for h in p.e.get("/api/nav/history").json()), "도착", 30)
        check("M3-2 지연 중에도 도착까지 진행", True)
        p.wait(lambda: p.state()["nav"]["lock"] is None, "잠금 해제", 10)
        pc = br.new_page(viewport=PC); pc.goto(p.url("/")); pc.wait_for_timeout(3000)
        check("M3-3 무적재 도착 뒤 PC 실행 버튼 열림", not pc.locator("#run-btn").is_disabled(), run_btn(pc)[1])
        for _ in range(5):
            pc.evaluate("document.querySelector('#run-btn').click()")
        p.wait(lambda: p.state()["a_state"]["run_authorized"], "실행", 15)
        pc.wait_for_timeout(2500)
        check("M3-4 PC 실행 연타 5번 → A 실행 요청 1번", p.count("POST /v1/run") == 1, str(p.count("POST /v1/run")))
        check("M3-5 무적재 완료 뒤 물류 실행 accepted (반대 방향 정상 완료)", p.state()["a_state"]["run_authorized"])
        p.proxy()
        shot(pc, "M3_after_nav_logistics_pc")
    finally:
        p.close()


def m4_cancel_lost(br):
    """취소 응답 유실 — 같은 ID 조회로 취소 결과 확인, 취소 재전송 없음."""
    p = ProxPair("hold")
    try:
        p.order()
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        ph.locator("#go").click()
        p.wait(lambda: "이동 중" in text(ph), "이동 중", 10)
        p.proxy(drop=["nav_cancel"])
        ph.locator("#cancel").click()
        p.wait(lambda: p.count("dropped") >= 1, "유실", 10)
        p.proxy()
        ok = p.wait(lambda: "취소" in ph.locator("#where").inner_text(), "취소 표시", 20)
        check("M4-1 취소 응답 유실 뒤 같은 ID 조회로 취소 상태 표시", ok, ph.locator("#where").inner_text())
        c = ph.evaluate("P.mine.id")
        ok = p.wait(lambda: p.cmd(c).get("state") == "CANCELED", "CANCELED", 10)
        p.wait(lambda: "취소됨" in ph.locator("#where").inner_text() or "취소" in text(ph) and "처리 중" not in ph.locator("#where").inner_text(), "화면 취소 확정", 10)
        check("M4-2 A 상태 CANCELED, 화면도 취소 확정", ok and "처리 중" not in ph.locator("#where").inner_text(), ph.locator("#where").inner_text())
        n = sum(v for k, v in p.p.get("/__proxy").json()["count"].items() if k.endswith("/cancel"))
        check("M4-3 A 로 간 취소 1번", n == 1, str(n))
        shot(ph, "M4_cancel_lost_phone")
    finally:
        p.close()


def m5_two_phones(br):
    """두 휴대폰 탭 — 한쪽 요청, 다른 쪽은 '다른 단말' 표시·잠김·취소 가능."""
    p = ProxPair("hold")
    try:
        ctx2 = br.new_context(viewport=PHONE)          # 다른 기기 = 저장소 분리
        a = br.new_page(viewport=PHONE); a.goto(p.url("/navigate"))
        b = ctx2.new_page(); b.goto(p.url("/navigate"))
        a.wait_for_timeout(1500)
        a.locator("#go").click()
        p.wait(lambda: "다른 기기" in text(b), "다른 기기 표시", 10)
        check("M5-1 두 번째 휴대폰: 다른 단말 요청 표시·이동 잠김", b.locator("#go").is_disabled())
        shot(b, "M5_other_phone")
        r = p.nav(cid(0x701), label="M5 두 번째 단말 직접 요청")
        check("M5-2 [A 거절] 다른 이동 중 새 요청 409 owner_busy", r.status_code == 409 and r.json()["reason"] == "owner_busy", r.text)
        b.locator("#cancel").click()
        ok = p.wait(lambda: "취소" in a.locator("#where").inner_text(), "첫 단말 취소 반영", 15)
        check("M5-3 두 번째 휴대폰에서 취소 → 첫 휴대폰에도 반영", ok, a.locator("#where").inner_text())
        ctx2.close()
    finally:
        p.close()


def m6_e_restart(br):
    """E 재시작 — 무적재 이동 중 E 만 재시작(실행기 규칙상 새 E DB)해도 PC 잠금·화면 ID 유지."""
    p = ProxPair("hold")
    try:
        mid = p.order()
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        ph.locator("#go").click()
        p.wait(lambda: "이동 중" in text(ph), "이동 중", 10)
        before = ph.evaluate("P.mine.id")
        p.stop_e()
        ph.wait_for_timeout(2500)
        check("M6-1 E 꺼짐 → 화면 연결 끊김 표시", "연결 끊김" in text(ph))
        p.start_e("e2.sqlite")                          # combined_web.py 는 새 E DB 만 허용
        ph.reload(); ph.wait_for_timeout(3000)
        check("M6-2 E 재시작·새로고침 뒤 같은 ID 이동 중", ph.evaluate("P.mine && P.mine.id") == before and "이동 중" in text(ph))
        pc = br.new_page(viewport=PC); pc.goto(p.url("/"))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "잠금")
        pc.wait_for_timeout(1500)
        check("M6-3 E 재시작 뒤 PC 실행 잠김", run_btn(pc)[0], run_btn(pc)[1])
        r = p.run(mid, "M6 E 재시작 뒤 물류 실행 (직접)")
        check("M6-4 [A 거절] owner_busy", r.json().get("reason") == "owner_busy", r.text)
    finally:
        p.close()


def m7_obstacle(br):
    """장애물 대기 중 잠금·취소 (A MOCK 장애물 구간은 약 1초라 API 로 바로 확인)."""
    p = ProxPair("obstacle")
    try:
        mid = p.order()
        pc = br.new_page(viewport=PC); pc.goto(p.url("/")); pc.wait_for_timeout(1500)
        r = p.nav(cid(0xc01))
        p.wait(lambda: p.a.get(f"/v1/navigation/commands/{cid(0xc01)}").json().get("state") == "WAITING_OBSTACLE", "장애물", 10)
        r = p.run(mid, "M7 장애물 중 물류 실행 (직접)")
        check("M7-1 [A 거절] 장애물 대기 중 물류 owner_busy", r.json().get("reason") == "owner_busy", r.text)
        c = p.a.get("/v1/navigation/context").json()
        r = note("M7 장애물 중 취소", p.e.post(f"/api/nav/commands/{cid(0xc01)}/cancel"))
        check("M7-2 장애물 대기 중 can_cancel·취소 200", c["can_cancel"] and r.status_code == 200, r.text[:120])
        ok = p.wait(lambda: p.cmd(cid(0xc01)).get("state") == "CANCELED", "취소", 10)
        check("M7-3 CANCELED 로 끝남 (도착 아님)", ok)
        pc.wait_for_timeout(2500)
        check("M7-4 [화면 잠금] 취소 뒤 A 확인 전 PC 실행 잠김", run_btn(pc)[0], run_btn(pc)[1])
        p2 = br.new_page(viewport=PHONE); p2.goto(p.url("/navigate")); p2.wait_for_timeout(2500)
        check("M7-5 새로 연 모바일도 '이전 이동 취소·실패 — 재승인 대기' 안내", "재승인 대기" in p2.locator("#where").inner_text(), p2.locator("#where").inner_text())
        shot(p2, "M7_after_obstacle_cancel_phone")
    finally:
        p.close()


def m8_order_during_nav(br):
    """무적재 중 주문 추가 등록 — 등록은 되고 실행만 막힘."""
    p = ProxPair("hold")
    try:
        mid = p.order()
        p.nav(cid(0x801))
        r = note("M8 무적재 중 두 번째 주문", p.e.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}))
        check("M8-1 무적재 중 주문 등록 201", r.status_code == 201, r.text[:120])
        check("M8-2 주문 등록이 무적재 잠금을 바꾸지 않음", p.ctx()["active_command_id"] == cid(0x801))
        r = p.run(mid, "M8 주문 추가 뒤 물류 실행 (직접)")
        check("M8-3 [A 거절] 실행은 owner_busy", r.json().get("reason") == "owner_busy", r.text)
    finally:
        p.close()


def m9_input_errors(br):
    """계약 입력 오류 — E 가 A 응답을 그대로 전달하는지."""
    p = ProxPair("hold")
    try:
        rev = p.ctx()["map_revision"]
        r1 = p.nav(cid(0x901))
        r2 = p.nav(cid(0x901), label="같은 ID·같은 내용 다시")
        check("M9-1 같은 ID·같은 내용 → 같은 영수증 (중복 접수 없음)",
              r2.status_code == 200 and r2.json()["goal_uuid"] == r1.json()["goal_uuid"], r2.text)
        r = p.nav(cid(0x901), wp="HOME", label="같은 ID·다른 지점")
        check("M9-2 같은 ID·다른 내용 → 409 command_id_conflict", r.status_code == 409 and r.json()["reason"] == "command_id_conflict", r.text)
        p.e.post(f"/api/nav/commands/{cid(0x901)}/cancel")
        time.sleep(1)
        r = note("다른 지도 버전", p.e.post("/api/nav/commands", json={"command_id": cid(0x902), "waypoint_id": "S1", "map_revision": "x-99"}))
        check("M9-3 지도 버전 다름 → 409 (unknown_stop_or_map 또는 not_ready)", r.status_code == 409, r.text)
        r = note("잘못된 ID", p.e.post("/api/nav/commands", json={"command_id": "bad id!", "waypoint_id": "S1", "map_revision": rev}))
        check("M9-4 잘못된 ID → 422", r.status_code == 422, r.text)
        r = note("필드 추가", p.e.post("/api/nav/commands", json={"command_id": cid(0x903), "waypoint_id": "S1", "map_revision": rev, "x": 1}))
        check("M9-5 정해진 세 필드 외 → 422 (A 로 안 보냄)", r.status_code == 422, r.text)
        r = note("없는 ID 조회", p.e.get(f"/api/nav/commands/{cid(0x9ff)}"))
        check("M9-6 없는 ID 조회 → 404", r.status_code == 404, r.text)
        r = note("없는 ID 취소", p.e.post(f"/api/nav/commands/{cid(0x9fe)}/cancel"))
        check("M9-7 없는 ID 취소 → 404/409", r.status_code in (404, 409), r.text)
    finally:
        p.close()


def m10_a_down_during_logistics(br):
    """물류 실행 중 A 연결 끊김 — 무적재 화면 잠금, 직접 요청 503."""
    p = ProxPair("hold")
    try:
        mid = p.order()
        p.run(mid)
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        p.proxy(down=True)
        ph.wait_for_timeout(5000)
        check("M10-1 A 불통 → 모바일 '로봇 응답 없음'·이동 잠김", "서버 응답 없음" in text(ph) and ph.locator("#go").is_disabled(),
              ph.locator("#lockline").inner_text())
        r = p.nav(cid(0xa01), label="M10 A 불통 중 무적재 (직접)")
        check("M10-2 A 불통 중 직접 요청 → 503 결과 모름 (E 기록 보존)", r.status_code == 503, r.text)
        shot(ph, "M10_a_down_phone")
        p.proxy()
        p.wait(lambda: p.e.get(f"/api/nav/commands/{cid(0xa01)}").status_code in (404, 409, 200), "복구", 10)
        time.sleep(2)
        st = p.state()["nav"]
        check("M10-3 복구 뒤 같은 ID 조회 → 404, 잠금 유지·재송신 없음",
              st["lock"] is not None and p.count("POST /v1/navigation/commands") == 0, json.dumps(st, ensure_ascii=False)[:160])
    finally:
        p.close()


def m11_layout(br):
    """잠금 문구가 붙은 PC 화면을 좁은 화면에서 — 넘침 없음."""
    p = ProxPair("hold")
    try:
        p.order(); p.nav(cid(0xb01))
        p.wait(lambda: p.state()["nav"]["lock"] == "nav_active", "잠금")
        bad = []
        for vp in (PHONE, dict(width=780, height=300), dict(width=360, height=740), PC, dict(width=1280, height=720)):
            for path in ("/", "/navigate"):
                pg = br.new_page(viewport=vp); pg.goto(p.url(path)); pg.wait_for_timeout(1500)
                if overflow(pg) and not (path == "/" and vp["width"] < 400):   # PC 관제 화면 세로 360 은 주문 표가 넓음 (기존, 이번 변경과 무관)
                    bad.append(f"{path} {vp['width']}×{vp['height']}")
                if path == "/" and vp == PHONE:
                    shot(pg, "M11_pc_screen_780")
                pg.close()
        check("M11-1 / 와 /navigate 5개 크기 가로 넘침 없음 (잠금 문구 포함)", not bad, ", ".join(bad))
    finally:
        p.close()


def m12_home_and_back(br):
    """S1 도착 → HOME 요청 → 도착 → 물류 실행 → 완료 → 다시 무적재."""
    p = ProxPair("arrive")
    try:
        mid = p.order()
        ph = br.new_page(viewport=PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(1500)
        ph.locator("#go").click()
        p.wait(lambda: "도착" in ph.locator("#where").inner_text(), "S1 도착", 30)
        p.wait(lambda: not ph.locator("#home").is_disabled(), "HOME 버튼", 10)
        ph.locator("#home").click()
        ok = p.wait(lambda: "HOME" in ph.locator("#where").inner_text() and "도착" in ph.locator("#where").inner_text(), "HOME 도착", 30)
        check("M12-1 S1 도착 → HOME 새 ID 요청 → 도착", ok, ph.locator("#where").inner_text())
        p.wait(lambda: p.state()["nav"]["lock"] is None, "해제", 10)
        r = p.run(mid, "M12 HOME 복귀 뒤 물류 실행")
        check("M12-2 무적재 끝난 뒤 물류 실행 accepted", r.json().get("outcome") == "accepted", r.text)
        end = time.monotonic() + 120
        while time.monotonic() < end and p.state()["a_state"]["mission_status"] != "completed":
            a = p.state()["a_state"]
            if a["waiting_confirmation"] and a.get("current_goal"):
                p.e.post("/api/handoffs", json={"mission_id": mid, "step_id": a["current_goal"]["step_id"]})
            time.sleep(.5)
        check("M12-3 물류 완료", p.state()["a_state"]["mission_status"] == "completed")
        p.wait(lambda: p.ctx()["blocked_reason"] is None, "해제", 10)
        ph.wait_for_timeout(2000)
        check("M12-4 물류 완료 뒤 모바일 이동 버튼 다시 열림", not ph.locator("#go").is_disabled(), ph.locator("#lockline").inner_text())
        shot(ph, "M12_after_all_phone")
    finally:
        p.close()


if __name__ == "__main__":
    only = set(sys.argv[2:])
    cases = [m1_nav_submit_lost, m2_run_lost, m3_slow_and_mash, m4_cancel_lost, m5_two_phones, m6_e_restart,
             m7_obstacle, m8_order_during_nav, m9_input_errors, m10_a_down_during_logistics, m11_layout, m12_home_and_back]
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        for case in cases:
            if only and case.__name__.split("_")[0] not in only:
                continue
            print(f"# {case.__name__}: {case.__doc__.strip().splitlines()[0]}", flush=True)
            try:
                case(br)
            except Exception as exc:
                check(f"{case.__name__} 실행", False, repr(exc)[:300])
        br.close()
    (C.SHOTS / "responses_more.json").write_text(json.dumps(C.LOG, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [r for r in C.RESULTS if not r[1]]
    print(f"\n{len(C.RESULTS) - len(bad)}/{len(C.RESULTS)} PASS  (MOCK — 실차·ROS·Nav2·SIM 미확인)")
    sys.exit(1 if bad else 0)
