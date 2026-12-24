"""강의실 통일 환경: PC 관제·휴대폰 같은 지점(S1·S2·G1·G2·HOME)·같은 지도. 물류 2건 → 무적재 이동."""
import os, subprocess, sys, tempfile, time
from pathlib import Path
TOOLS = Path(__file__).resolve().parents[3] / "tools" / "classroom"   # 강의실 지도 시험 도구 (지도는 ~/maps, 저장소 밖)
import httpx
from playwright.sync_api import sync_playwright
sys.path.insert(0, os.path.dirname(__file__))
SH = sys.argv[1]; sys.argv = sys.argv[:2]
import nav1218_z as Z
T = TOOLS; REPO = Path(__file__).resolve().parents[4]
ap, ep = Z.port(), Z.port(); d = tempfile.mkdtemp(prefix="room_")
A = subprocess.Popen([sys.executable, str(T / "combined_mock_sensors.py"), "--database", f"{d}/a.sqlite", "--port", str(ap)], cwd=REPO, env=Z.ENV,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(1.5)
E = subprocess.Popen([sys.executable, str(T / "combined_web_classroom.py"), "--database", f"{d}/e.sqlite", "--port", str(ep), "--a-port", str(ap)],
                     cwd=REPO, env=Z.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
e = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
Z.wait(lambda: e.get("/api/config").status_code == 200, "E")
st = lambda: e.get("/api/state").json()["a_state"]
sens = lambda n, v: e.post("/api/mock/sensors", json={"slot": n, "value": v})
try:
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        pc = br.new_page(viewport=Z.PC); pc.goto(f"http://127.0.0.1:{ep}/"); pc.wait_for_timeout(3000)
        opts = pc.locator("select[name=pickup] option").all_inner_texts()
        Z.check("R1 PC 주문 지점이 휴대폰과 같은 이름 (S1·S2·G1·G2·HOME)", all(any(w in o for o in opts) for w in ("S1", "S2", "G1", "G2", "HOME")) and not any("PICKUP" in o for o in opts), str(opts))
        has_map = pc.evaluate("!!(S.map && S.map.W)")
        Z.check("R2 PC 관제에 강의실 지도", has_map and e.get("/api/config").json()["map"]["source"] == "map.yaml", "")
        Z.shot(pc, "R2_pc_map")
        ho = br.new_page(viewport=Z.PHONE); ho.goto(f"http://127.0.0.1:{ep}/handoff")
        Z.pc_order(pc, "S1", "G1"); Z.pc_order(pc, "S2", "G2")
        rows = e.get("/api/job-requests").json()
        Z.check("R3 PC 주문 S1→G1, S2→G2 접수", len(rows) == 2 and all(r["status"] == "ACCEPTED" for r in rows), str([(r["pickup"], r["dropoff"], r["status"], r.get("reason")) for r in rows]))
        Z.wait(lambda: not pc.locator("#run-btn").is_disabled(), "실행", 20); pc.locator("#run-btn").click()
        seq = []
        end = time.monotonic() + 200
        while time.monotonic() < end and st()["mission_status"] != "completed":
            a = st()
            if a["waiting_confirmation"]:
                step = next(s for s in a["steps"] if s["step_id"] == a["current_goal"]["step_id"])
                slot = a["bag_slots"]["target_slot"]
                ho.wait_for_timeout(1200)
                seq.append(f"{step['waypoint_id']}:{step['kind'][0]}{slot} '{ho.locator('#where').inner_text()}'")
                if len(seq) == 1: Z.shot(ho, "R4_handoff"); Z.shot(pc, "R4_pc")
                sens(slot, step["kind"] == "PICKUP"); ho.wait_for_timeout(1500)
                ho.locator("#btn").click(); ho.wait_for_timeout(1500)
            time.sleep(.3)
        Z.observe("R4 인계 순서", " → ".join(seq))
        Z.check("R4 휴대폰 인계 + 센서로 물류 2건 완료", st()["mission_status"] == "completed" and len(seq) == 4, "")
        ho.wait_for_timeout(3000)
        Z.navopen(ho)
        fr = ho.frame_locator("#navframe")
        Z.wait(lambda: Z.navopen(ho), "무적재", 15); ho.wait_for_timeout(2500)
        stops = [b.inner_text().split("\n")[0] for b in fr.locator("#stops button").all()]
        Z.check("R5 운행 끝 → 휴대폰 무적재 이동, 목적지 S1·S2·G1·G2 (PC 와 같은 이름)", stops == ["S1", "S2", "G1", "G2"], str(stops))
        fr.locator("#stops button", has_text="G2").click(); fr.locator("#go").click()
        Z.wait(lambda: "G2" in fr.locator("#where").inner_text() and "도착" in fr.locator("#where").inner_text(), "G2", 30); ho.wait_for_timeout(2000)
        Z.check("R6 무적재 G2 이동 도착", fr.locator("#here").inner_text() == "G2", fr.locator("#maptag").inner_text())
        Z.shot(ho, "R6_nav_g2"); pc.wait_for_timeout(1500); Z.shot(pc, "R6_pc_after_nav")
        br.close()
finally:
    for p in (E, A): p.terminate(); p.wait(10)
print(f"\n{sum(r[1] for r in Z.RES)}/{len(Z.RES)} PASS")
