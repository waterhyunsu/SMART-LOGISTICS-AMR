"""수동 센서(자동 변경 끔): 가방을 넣고/빼야(센서 버튼) 인계 확인이 열리는지, PC 센서 버튼이 결합 MOCK 에서 동작하는지."""
import os, subprocess, sys, tempfile, time
from pathlib import Path
TOOLS = Path(__file__).resolve().parents[3] / "tools" / "classroom"   # 강의실 지도 시험 도구 (지도는 ~/maps, 저장소 밖)
import httpx
from playwright.sync_api import sync_playwright

sys.path.insert(0, os.path.dirname(__file__))
SH = Path(sys.argv[1]); SH.mkdir(parents=True, exist_ok=True)
sys.argv = sys.argv[:2]
import nav1218_z as Z

REPO = Path(__file__).resolve().parents[4]
ap, ep = Z.port(), Z.port(); d = tempfile.mkdtemp(prefix="sens_")
A = subprocess.Popen([sys.executable, str(TOOLS / "combined_mock_sensors.py"), "--database", f"{d}/a.sqlite",
                      "--port", str(ap)], cwd=REPO, env=Z.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(1.5)
E = subprocess.Popen([sys.executable, str(TOOLS / "combined_web_classroom.py"),   # 물류 지점도 강의실 이름 (A 도구와 같게)
                      "--database", f"{d}/e.sqlite", "--port", str(ep), "--a-port", str(ap)],
                     cwd=REPO, env=Z.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
e = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
Z.wait(lambda: e.get("/api/config").status_code == 200, "E")
st = lambda: e.get("/api/state").json()["a_state"]
try:
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        pc = br.new_page(viewport=Z.PC); pc.goto(f"http://127.0.0.1:{ep}/"); pc.wait_for_timeout(2500)
        Z.check("S0 PC 도구: 자동 변경 꺼짐 표시, 센서 버튼 1번·2번", "꺼짐" in pc.locator("#sensor-auto").inner_text()
                and pc.locator("#sensor-buttons [data-slot]").count() == 6, pc.locator("#sensor-auto").inner_text())
        sp = br.new_page(viewport=Z.PHONE); sp.goto(f"http://127.0.0.1:{ep}/sensors"); sp.wait_for_timeout(2000)
        sp.locator("#s2 button.in").click(); sp.wait_for_timeout(1200); o1 = st()["bag_slots"]["occupied"]
        sp.locator("#s2 button.out").click(); sp.wait_for_timeout(1200); o2 = st()["bag_slots"]["occupied"]
        Z.check("S0b /sensors 페이지 '가방 넣기'·'꺼내기' → A 센서 값", o1 == [False, True] and o2 == [False, False] and "꺼짐" in sp.locator("#auto").inner_text(),
                f"{o1} {o2} {sp.locator('#auto').inner_text()}")
        ho = br.new_page(viewport=Z.PHONE); ho.goto(f"http://127.0.0.1:{ep}/handoff")
        m = e.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G1"}).json()["mission_id"]
        time.sleep(1); e.post("/api/mission/run", json={"mission_id": m})
        Z.wait(lambda: st()["waiting_confirmation"], "PICKUP 도착", 60)
        ho.wait_for_timeout(4000)
        b = ho.locator("#btn")
        Z.check("S1 도착 4초 지나도 센서 그대로 → 적재 확인 버튼 잠김", st()["bag_slots"]["occupied"] == [False, False] and b.is_disabled(),
                Z.txt(ho, "say", "sub") + " | " + b.inner_text())
        Z.shot(ho, "S1_wait_bag")
        pc.locator('#sensor-buttons [data-slot="1"][data-value="true"]').click(); ho.wait_for_timeout(1500)
        Z.check("S2 PC 센서 버튼 '1번 감지' → 휴대폰 1번 칸 감지됨, 확인 버튼 열림", st()["bag_slots"]["occupied"][0] is True and not b.is_disabled(),
                Z.txt(ho, "slots") + " | " + b.inner_text())
        Z.shot(ho, "S2_bag_in")
        b.click(); Z.wait(lambda: not st()["waiting_confirmation"], "출발", 10)
        Z.wait(lambda: st()["waiting_confirmation"], "DROP 도착", 60); ho.wait_for_timeout(3000)
        Z.check("S3 G1 도착: 가방 그대로면 하역 확인 잠김", ho.locator("#btn").is_disabled(), Z.txt(ho, "say") + " | " + ho.locator("#btn").inner_text())
        sp.wait_for_timeout(500); Z.check("S3b 센서 페이지에 'G1 도착 — 가방을 꺼낼 차례'", "꺼낼 차례" in sp.locator("#s1").inner_text(), sp.locator("#s1 .hint").inner_text())
        Z.shot(sp, "S3b_sensors_drop")
        sp.locator("#s1 button.out").click(); ho.wait_for_timeout(1500)
        Z.check("S4 가방 꺼냄(센서 비어 있음) → 하역 확인 열림", not ho.locator("#btn").is_disabled(), ho.locator("#btn").inner_text())
        ho.locator("#btn").click()
        Z.wait(lambda: st()["mission_status"] == "completed", "완료", 60); ho.wait_for_timeout(2500)
        Z.check("S5 완료·칸 빔 → 인계 화면 안에 무적재 이동", Z.navopen(ho))
        e.post("/api/mock/sensors", json={"slot": 2, "value": True}); ho.wait_for_timeout(2500)
        Z.check("S6 완료 뒤 2번 칸에 물건 → 무적재 내려가고 '2번 칸을 비워 주세요'", not Z.navopen(ho) and "2번 칸을" in ho.locator("#say").inner_text(), Z.txt(ho, "where", "say"))
        e.post("/api/mock/sensors", json={"slot": 2, "value": False}); ho.wait_for_timeout(2500)
        Z.check("S7 다시 비우면 무적재 이동", Z.navopen(ho))
        mid1 = m   # 완료된 1회차 미션 (다음 운행이 이미 열렸을 수도 있어 지금 값이 아니라 처음 값)
        Z.wait(lambda: st()["mission_id"] != mid1, "새 운행", 15)
        a2 = st()
        Z.check("S8 완료·HOME·칸 빔 → 몇 초 뒤 새 운행(새 mission_id, 빈 단계)", a2["mission_status"] == "idle" and not a2["steps"], f"{mid1[-6:]} → {a2['mission_id'][-6:]}")
        pc.reload(); pc.wait_for_timeout(2500)
        Z.pc_order(pc, "S1", "G1")
        rows = e.get("/api/job-requests").json()
        Z.check("S9 새 운행에 PC 화면으로 주문 접수", rows[0]["status"] == "ACCEPTED" and rows[0]["mission_id"] == a2["mission_id"],
                f"{rows[0]['status']} {rows[0].get('reason')}")
        Z.wait(lambda: not pc.locator("#run-btn").is_disabled(), "실행 버튼", 20)
        pc.locator("#run-btn").click()
        Z.wait(lambda: st()["waiting_confirmation"], "PICKUP 도착(2회차)", 60); ho.wait_for_timeout(2000)
        Z.check("S10 2회차 실행 → 휴대폰 인계 화면 복귀·적재 안내", not Z.navopen(ho) and "넣어" in ho.locator("#say").inner_text(),
                Z.txt(ho, "where", "say"))
        e.post("/api/mock/sensors", json={"slot": 1, "value": True}); ho.wait_for_timeout(1500); ho.locator("#btn").click()
        Z.wait(lambda: st()["waiting_confirmation"] and st()["current_goal"]["waypoint_id"] == "G1", "DROP(2회차)", 60); ho.wait_for_timeout(1500)
        e.post("/api/mock/sensors", json={"slot": 1, "value": False}); ho.wait_for_timeout(1500); ho.locator("#btn").click()
        Z.wait(lambda: st()["mission_status"] == "completed", "2회차 완료", 60); ho.wait_for_timeout(2500)
        Z.check("S11 2회차 완료 → 무적재 이동 다시 열림", Z.navopen(ho))
        Z.shot(ho, "S11_second_done")
        br.close()
finally:
    for p in (E, A):
        p.terminate(); p.wait(10)
print(f"\n{sum(r[1] for r in Z.RES)}/{len(Z.RES)} PASS")
