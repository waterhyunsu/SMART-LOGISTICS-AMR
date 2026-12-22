"""무적재 이동 화면 브라우저 시나리오 (E 서버 + A 로컬 MOCK). 실행: python3 web_control/tests/browser/nav_scenarios.py
Playwright·Chromium 필요. 실차·A 서버 연결 없음. 캡처: web_control/tests/browser/shots/"""
import json, os, subprocess, sys, time, urllib.request
from playwright.sync_api import sync_playwright
WEB = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
PORT = int(os.getenv("NAV_TEST_PORT", "8051")); URL = f"http://127.0.0.1:{PORT}"
SH = os.path.join(os.path.dirname(__file__), "shots"); os.makedirs(SH, exist_ok=True)
R = []
def ck(n, c, d=""): R.append(c); print("OK  " if c else "FAIL", n, "" if c else str(d)[:300])
def http(m, p, b=None):
    r = urllib.request.Request(URL + p, data=None if b is None else json.dumps(b).encode(), method=m, headers={"Content-Type": "application/json"})
    try: return json.loads(urllib.request.urlopen(r, timeout=10).read())
    except urllib.error.HTTPError as e: return json.loads(e.read() or b"{}")
def mock(a, b=None): return http("POST", f"/api/nav/mock/{a}", b or {})
def st(): return mock("state")
env = {**os.environ, "RUN_MODE": "MOCK", "NAV_MODE": "MOCK", "DB_PATH": f"/tmp/nav_{time.time_ns()}.db", "AUTO_SYNC": "1"}
srv = subprocess.Popen([sys.executable, "-m", "uvicorn", "app.main:app", "--port", str(PORT)], cwd=WEB, env=env,
                       stdout=subprocess.DEVNULL, stderr=open("/tmp/nav_srv.log", "w"))
for _ in range(80):
    try: urllib.request.urlopen(URL + "/api/nav/config", timeout=.5); break
    except Exception: time.sleep(.15)
try:
    with sync_playwright() as pw:
        b = pw.chromium.launch(); errs = []
        def page(w=780, h=360, touch=True, q=""):
            ctx = b.new_context(viewport={"width": w, "height": h}, device_scale_factor=2, has_touch=touch)
            p = ctx.new_page(); p.on("pageerror", lambda e: errs.append(str(e))); p.goto(URL + "/navigate" + q); p.wait_for_timeout(1300); return p
        def txt(p): return p.inner_text("#where") + " | " + p.inner_text("#say").replace("\n", " ")
        def wait(p, s, t=6):
            for _ in range(int(t * 10)):
                if s in txt(p): return True
                p.wait_for_timeout(100)
            return False
        def lock(p): return p.inner_text("#lockline")
        def cur(p): return p.evaluate("P.mine && {id:P.mine.id, st:P.mine.r&&P.mine.r.state, rev:P.mine.r&&P.mine.r.revision, err:P.mine.error, comm:P.mine.comm}")
        def fits(p): return p.evaluate("document.documentElement.scrollWidth<=innerWidth && document.documentElement.scrollHeight<=innerHeight+1")

        print("# 1 진입·잠금")
        pg = page()
        ck("1 운영 화면에는 좌표를 보이지 않음 (진행자 모드에서만)", pg.inner_text("#pose").strip() == "" and pg.inner_text("#here") in ("정지 지점 밖", "HOME", "S1"), pg.inner_text("#here"))
        ck("1 허용 지점만 (S1), HOME 은 별도 버튼", pg.eval_on_selector_all("#stops button", "b=>b.map(x=>x.dataset.wp)") == ["S1"])
        ck("1 준비 전 → 새 이동 잠금 (사유 표시)", pg.is_disabled("#go") and "준비" in lock(pg), lock(pg))
        pg.screenshot(path=f"{SH}/01_not_ready.png")
        print("# 2 접수·이동·도착 (중복 클릭)")
        mock("ready", {"ok": True}); pg.wait_for_timeout(1300)
        ck("2 준비 뒤 '현재 위치 → S1 이동 요청'", pg.inner_text("#go") == "현재 위치 → S1 이동 요청" and not pg.is_disabled("#go"), pg.inner_text("#go"))
        pg.screenshot(path=f"{SH}/02_ready.png")
        pg.evaluate("()=>{const g=document.getElementById('go'); g.click(); g.click(); g.click()}"); pg.tap("#go", force=True)
        ck("2 접수 표시 (이동 중 아님)", wait(pg, "이동 접수됨") and "이동 중" not in txt(pg), txt(pg))
        ck("2 중복 클릭 → A 접수 1건", st()["accepts"] == 1, st()["accepts"])
        pg.screenshot(path=f"{SH}/03_accepted.png")
        mock("dispatch"); ck("2 D 수락 → 이동 중", wait(pg, "S1로 이동 중"), txt(pg))
        ck("2 이동 중 취소 버튼 (can_cancel)", pg.is_visible("#cancel") and not pg.is_disabled("#cancel"))
        pg.screenshot(path=f"{SH}/04_navigating.png")
        mock("result", {"outcome": "ARRIVED", "stale": True}); pg.wait_for_timeout(1300)
        ck("2 오래된 UUID 도착 무시", "이동 중" in txt(pg), txt(pg))
        mock("result", {"outcome": "ARRIVED"}); ck("2 도착", wait(pg, "S1 도착"))
        ck("2 현재 위치 S1 (도착 영수증), 자동 출발 없음", "S1" in pg.inner_text("#here") and st()["active"] is None)
        ck("2 운영 화면에는 요청 번호·revision을 보이지 않음", pg.inner_text("#ids").strip() == "", pg.inner_text("#ids"))
        pg.screenshot(path=f"{SH}/05_arrived.png")
        print("# 3 HOME 별도 요청")
        n = st()["accepts"]; pg.click("#home"); ok = wait(pg, "HOME 이동 접수됨")
        ck("3 HOME 은 새 ID", ok and st()["accepts"] == n + 1 and cur(pg)["id"] != list(st()["rows"])[0])
        mock("dispatch"); mock("result", {"outcome": "ARRIVED"}); wait(pg, "HOME 도착")
        print("# 4 장애물 대기")
        pg.click("#go"); wait(pg, "이동 접수됨"); mock("dispatch"); mock("obstacle", {"on": True})
        ck("4 장애물 대기 표시", wait(pg, "장애물 대기"), txt(pg)); pg.screenshot(path=f"{SH}/06_obstacle.png")
        mock("obstacle", {"on": False}); ck("4 해소 → 이동 중", wait(pg, "이동 중"))
        print("# 5 취소 (중복 누름) → 취소 결과")
        pg.evaluate("()=>{const c=document.getElementById('cancel'); c.click(); c.click()}")
        ck("5 취소 처리 중, 취소 버튼 사라짐", wait(pg, "취소 처리 중") and not pg.is_visible("#cancel"), txt(pg))
        ck("5 취소 처리 중 새 이동 잠금", pg.is_disabled("#go") and pg.is_disabled("#home"))
        pg.screenshot(path=f"{SH}/07_canceling.png")
        mock("result", {"outcome": "CANCELED"}); ck("5 취소 확정 → 이동 취소됨", wait(pg, "이동 취소됨"))
        ck("5 취소 뒤 새 준비 필요 → 잠금", pg.is_disabled("#go") and ("준비" in lock(pg) or "재승인 대기" in lock(pg)), lock(pg))
        print("# 6 취소·도착 경합")
        mock("ready", {"ok": True}); pg.wait_for_timeout(1200); pg.click("#go"); wait(pg, "이동 접수됨"); mock("dispatch"); wait(pg, "이동 중")
        pg.click("#cancel"); wait(pg, "취소 처리 중"); mock("result", {"outcome": "ARRIVED"})
        ck("6 취소 중 도착 → 같은 목표의 결과(도착)", wait(pg, "S1 도착"), txt(pg))
        print("# 7 취소 경로 없음")
        mock("cancel_enabled", {"on": False}); pg.click("#home"); wait(pg, "이동 접수됨"); mock("dispatch"); wait(pg, "이동 중")
        ck("7 can_cancel=false → 취소 버튼 없음", not pg.is_visible("#cancel"))
        mock("cancel_enabled", {"on": True}); mock("result", {"outcome": "ARRIVED"}); wait(pg, "HOME 도착")
        print("# 8 A 재시작 → REVIEW → 종결 → 위치 미확인")
        pg.click("#go"); wait(pg, "이동 접수됨"); mock("dispatch"); mock("restart")
        ck("8 재시작 → 관제 확인 대기, 잠금", wait(pg, "관제 확인 대기") and pg.is_disabled("#go") and not pg.is_visible("#cancel"), txt(pg))
        late = mock("result", {"outcome": "ARRIVED"}); pg.wait_for_timeout(1200)
        ck("8 늦은 도착 무시", late["applied"] is False and "관제 확인 대기" in txt(pg))
        pg.screenshot(path=f"{SH}/08_review.png")
        mock("close_review"); ck("8 종결 → 결과 미확인 종결 (도착 아님)", wait(pg, "결과 미확인으로 종료"))
        ck("8 위치 미확인 → 새 이동 잠금", pg.inner_text("#here") == "위치 미확인" and "위치 미확인" in lock(pg), lock(pg))
        pg.screenshot(path=f"{SH}/09_closed_pose_unknown.png")
        mock("pose", {"known": True}); mock("ready", {"ok": True}); pg.wait_for_timeout(1300)
        ck("8 위치 확인·준비 → 다시 가능", not pg.is_disabled("#go"))
        print("# 9 응답 유실 · 지연 → 같은 ID")
        n = st()["accepts"]; mock("faults", {"drop": True}); pg.click("#go")
        ck("9 유실 → 같은 ID 조회로 접수, 1건", wait(pg, "이동 접수됨", 8) and st()["accepts"] == n + 1, (txt(pg), st()["accepts"] - n))
        mock("result", {"outcome": "ARRIVED"}); wait(pg, "도착")
        # 지연 8초: E 3초 시간 초과 뒤 '결과 미확인'이 약 5초 보인다 (VM 부하 때 5초 지연은 표시 구간이 짧아 놓침)
        n = st()["accepts"]; mock("faults", {"delay": 8}); pg.click("#home")
        ok1 = wait(pg, "결과 미확인", 10); ok2 = wait(pg, "HOME 이동 접수됨", 15)
        ck("9 8초 지연(E 3초 시간 초과) → 결과 미확인 → 같은 ID로 접수, 1건", ok1 and ok2 and st()["accepts"] == n + 1, (ok1, ok2, txt(pg)))
        pg.screenshot(path=f"{SH}/10_unconfirmed_after.png")
        print("# 10 A 불통 중 도착 → 복구")
        mock("faults", {"unavailable": True}); pg.wait_for_timeout(1500)
        ck("10 A 불통 → 마지막 확인 표시, 새 이동 잠금", ("연결 확인 중" in txt(pg) or "서버 응답 없음 (마지막 확인)" in txt(pg)) and pg.is_disabled("#go"), txt(pg))
        mock("faults", {"unavailable": False}); mock("result", {"outcome": "ARRIVED"}); mock("faults", {"unavailable": True}); mock("faults", {"unavailable": False})
        ck("10 복구 → 같은 ID 조회로 도착", wait(pg, "HOME 도착"), txt(pg))
        print("# 11 A에 안 닿음 → 404 → 미접수 종결")
        ck("11 (사전) 요청 가능 상태", not pg.is_disabled("#go"))
        # 화면은 아직 정상인데 누르는 순간 A가 불통 → 요청이 A에 닿지 않음
        pg.evaluate("async()=>{await fetch('/api/nav/mock/faults',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({unavailable:true})}); document.getElementById('go').click()}")
        pg.wait_for_timeout(1500)
        ck("11 A 불통 중 요청 → 결과 미확인 (새 요청 잠금)", "결과 미확인" in txt(pg) and pg.is_disabled("#go"), txt(pg))
        mock("faults", {"unavailable": False})
        ck("11 404 → '요청을 찾지 못했어요', 재송신 버튼 없음(가이드 A-5), 새 이동 잠금", wait(pg, "접수 확인 안 됨") and not pg.is_visible("#resend") and pg.is_disabled("#go"), txt(pg))
        pg.screenshot(path=f"{SH}/11_not_found.png")
        mock("retire", {"command_id": cur(pg)["id"]})
        ck("11 A가 미접수 종결 → '이 요청은 종료됐어요', 출발 없음", wait(pg, "요청 종료") and st()["active"] is None, txt(pg))
        ck("11 종결 뒤 새 이동 가능", not pg.is_disabled("#go"))
        print("# 12 지도 버전 · 모드")
        mock("map", {"revision": "classroom-example-02"}); pg.wait_for_timeout(1300)
        ck("12 지도 바뀜 → 표시 갱신, 로그에 선택 지움", "classroom-example-02" in pg.inner_text("#map") and any("지도 버전 바뀜" in x["text"] for x in pg.evaluate("P.log")))
        n = st()["accepts"]; pg.click("#go"); ok = wait(pg, "이동 접수됨")
        ck("12 새 지도 버전으로 요청 접수", ok and st()["rows"][cur(pg)["id"]]["map_revision"] == "classroom-example-02")
        mock("result", {"outcome": "ARRIVED"}); wait(pg, "도착"); mock("map", {"revision": "classroom-example-01"})
        mock("mode", {"mode": "REAL"}); pg.wait_for_timeout(1300)
        ck("12 응답 모드 REAL ≠ 화면 MOCK → 잠금", pg.is_disabled("#go") and "모드" in lock(pg), lock(pg))
        pg.screenshot(path=f"{SH}/12_mode_mismatch.png"); mock("mode", {"mode": "MOCK"}); pg.wait_for_timeout(1200)
        print("# 13 물류 미션 점유")
        http("POST", "/api/job-requests", {"pickup": "PICKUP_1", "dropoff": "DROP_1"})
        mid = http("GET", "/api/state")["a_state"]["mission_id"]; http("POST", "/api/mission/run", {"mission_id": mid}); pg.wait_for_timeout(1300)
        ck("13 물류 미션 실행 중 → 다른 작업 점유 잠금", pg.is_disabled("#go") and "물류 운행 중" in lock(pg), lock(pg))
        pg.screenshot(path=f"{SH}/13_logistics_busy.png")
        print("# 14 다른 단말 · 새로고침 (새 서버)")
        pg.context.close()
    srv.terminate(); srv.wait(5)
    env["DB_PATH"] = f"/tmp/nav_{time.time_ns()}.db"
    srv = subprocess.Popen([sys.executable, "-m", "uvicorn", "app.main:app", "--port", str(PORT)], cwd=WEB, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(80):
        try: urllib.request.urlopen(URL + "/api/nav/config", timeout=.5); break
        except Exception: time.sleep(.15)
    with sync_playwright() as pw:
        b = pw.chromium.launch(); errs2 = []
        def page(w=780, h=360, q=""):
            ctx = b.new_context(viewport={"width": w, "height": h}, device_scale_factor=2)
            p = ctx.new_page(); p.on("pageerror", lambda e: errs2.append(str(e))); p.goto(URL + "/navigate" + q); p.wait_for_timeout(1300); return p
        txt = lambda p: p.inner_text("#where") + " | " + p.inner_text("#say").replace("\n", " ")
        def wait(p, s, t=6):
            for _ in range(int(t * 10)):
                if s in txt(p): return True
                p.wait_for_timeout(100)
            return False
        mock("ready", {"ok": True}); pc = page(1440, 900); ph = page()
        ph.click("#go"); wait(ph, "이동 접수됨"); mock("dispatch"); wait(ph, "이동 중")
        ck("14 PC(다른 단말)도 활성 명령을 따로 조회 → 이동 중 (다른 기기 요청)", wait(pc, "다른 기기 요청"), txt(pc))
        ck("14 PC 새 이동 잠금 (다른 작업 점유)", pc.is_disabled("#go"))
        pc.screenshot(path=f"{SH}/14_pc_other_device.png")
        pc.click("#cancel"); ck("14 PC에서 취소 → 휴대폰도 취소 처리 중", wait(ph, "취소 처리 중"), txt(ph))
        mock("result", {"outcome": "CANCELED"}); wait(ph, "이동 취소됨"); mock("ready", {"ok": True})
        ph.click("#go"); wait(ph, "이동 접수됨"); mid = ph.evaluate("P.mine.id"); ph.reload(); ph.wait_for_timeout(1500)
        ck("14 새로고침 → 같은 ID로 이어 조회", ph.evaluate("P.mine.id") == mid and "이동 접수됨" in txt(ph))
        mock("result", {"outcome": "ARRIVED"}); wait(ph, "도착")
        print("# 15 화면 크기")
        bad = []
        for w, h in [(780, 360), (780, 300), (740, 340), (412, 915), (1440, 900), (1280, 720)]:
            ph.set_viewport_size({"width": w, "height": h}); ph.wait_for_timeout(150)
            if not ph.evaluate("document.documentElement.scrollWidth<=innerWidth && (innerHeight>800 || document.documentElement.scrollHeight<=innerHeight+1)"): bad.append((w, h))
        ck("15 780×360·780×300·740×340·세로·PC 1440×900·1280×720 넘침 없음", not bad, bad)
        pc.screenshot(path=f"{SH}/15_pc_arrived.png")
        print("# 16 예제 13건 화면 적용 (?test=1)")
        t = page(q="?test=1")
        def ex(*ns):
            for n in ns: t.click(f'#ex button[data-i="{n-1}"]'); t.wait_for_timeout(50)
            return t.evaluate("P.mine && {id:P.mine.id, st:P.mine.r&&P.mine.r.state, err:P.mine.error&&P.mine.error.reason}")
        exp = {1: ("A01", None, "not_ready"), 2: ("A02", None, "unknown_stop_or_map"), 3: ("A03", "ACCEPTED", None), 4: ("A03", "ACCEPTED", None),
               5: ("A03", "ACCEPTED", None), 6: ("A03", "ACCEPTED", None), 7: ("A03", "ACCEPTED", None), 8: ("A03", "ARRIVED", None),
               9: ("A05", "ACCEPTED", None), 10: ("A05", "ARRIVED", None), 11: ("A06", "ACCEPTED", None), 12: ("A06", "REVIEW", None), 13: ("A06", "REVIEW", None)}
        okall = True
        for n in range(1, 14):
            s = ex(n)
            if (s["id"], s["st"], s["err"]) != exp[n]: okall = False; print("   예제", n, s)
            if n in (3, 8, 12): t.screenshot(path=f"{SH}/ex{n:02d}.png")
        ck("16 예제 1~13 순서대로 기대와 같음", okall)
        t.click("#ex-clear"); t.wait_for_timeout(300); s = ex(3, 8, 7); ck("16 8 뒤 7 → 도착 유지", s["st"] == "ARRIVED", s)
        t.click("#ex-clear"); t.wait_for_timeout(300); s = ex(3, 8, 9, 3, 8); ck("16 A05 뒤 A03 응답 → A05 유지", s["id"] == "A05" and s["st"] == "ACCEPTED", s)
        ck("JS 오류 없음", not errs and not errs2, (errs + errs2)[:3])
        b.close()
finally:
    srv.terminate()
print(f"\n합계 {len(R)} 중 통과 {sum(R)}")
sys.exit(0 if all(R) else 1)
