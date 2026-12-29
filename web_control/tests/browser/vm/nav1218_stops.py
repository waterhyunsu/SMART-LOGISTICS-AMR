"""강의실 지도 맞춤 MOCK(HOME=0,0, 목적지 4개): 시작부터 HOME 인식, 여러 목적지 선택·이동, 지도 점 위치."""
import os, subprocess, sys, tempfile, time
from pathlib import Path
TOOLS = Path(__file__).resolve().parents[3] / "tools" / "classroom"   # 강의실 지도 시험 도구 (지도는 ~/maps, 저장소 밖)
import httpx
from playwright.sync_api import sync_playwright
sys.path.insert(0, os.path.dirname(__file__))
SH = sys.argv[1]; sys.argv = sys.argv[:2]
import nav1218_z as Z
REPO = Path(__file__).resolve().parents[4]
ap, ep = Z.port(), Z.port(); d = tempfile.mkdtemp(prefix="stops_")
A = subprocess.Popen([sys.executable, str(TOOLS / "combined_mock_sensors.py"), "--database", f"{d}/a.sqlite", "--port", str(ap)],
                     cwd=REPO, env=Z.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(1.5)
E = subprocess.Popen([sys.executable, str(TOOLS / "combined_web_classroom.py"), "--database", f"{d}/e.sqlite", "--port", str(ep), "--a-port", str(ap)],
                     cwd=REPO, env=Z.ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
e = httpx.Client(base_url=f"http://127.0.0.1:{ep}", trust_env=False, timeout=10)
Z.wait(lambda: e.get("/api/config").status_code == 200, "E")
try:
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        ho = br.new_page(viewport=Z.PHONE); ho.goto(f"http://127.0.0.1:{ep}/handoff"); ho.wait_for_timeout(3500)
        Z.navopen(ho)
        fr = ho.frame_locator("#navframe")
        stops = [b.inner_text() for b in fr.locator("#stops button").all()]
        Z.check("P1 목적지 버튼 S1·S2·G1·G2, 미리 고르지 않음", stops == ["S1", "S2", "G1", "G2"] and "목적지를 고르세요" in fr.locator("#go").inner_text(), f"{stops} {fr.locator('#go').inner_text()}")
        Z.check("P2 시작부터 HOME 인식 (지도 버전 같음, 원점 0.3 m 안) → HOME 복귀 잠김", fr.locator("#home").is_disabled() and "지금 HOME" in fr.locator("#home").inner_text(),
                fr.locator("#home").inner_text() + " | tag=" + fr.locator("#maptag").inner_text())
        Z.check("P3 지도 문구: 버전 다름 없음, 현재 위치 HOME", "버전 다름" not in fr.locator("#maptag").inner_text() and fr.locator("#here").inner_text() == "HOME", fr.locator("#maptag").inner_text())
        Z.shot(ho, "P_start")
        for wp in ("G1", "S2", "G2", "S1"):
            fr.locator("#stops button", has_text=wp).click(); ho.wait_for_timeout(300)
            go_txt = fr.locator("#go").inner_text(); fr.locator("#go").click()
            Z.wait(lambda: "도착" in fr.locator("#where").inner_text() and wp in fr.locator("#where").inner_text(), f"{wp} 도착", 30)
            ho.wait_for_timeout(2500)
            pose = e.get("/api/nav/context").json()["current_pose"]
            b = fr.locator("#stops button", has_text=wp)
            Z.check(f"P4 {wp} 이동·도착, 현재 위치 {wp}, {wp} 버튼 잠김(현재)", fr.locator("#here").inner_text() == wp and b.is_disabled() and "현재" in b.inner_text(),
                    f"{go_txt} → pose=({pose['x_m']},{pose['y_m']}) tag={fr.locator('#maptag').inner_text()}")
            Z.shot(ho, f"P_{wp}")
        fr.locator("#home").click()
        Z.wait(lambda: "HOME" in fr.locator("#where").inner_text() and "도착" in fr.locator("#where").inner_text(), "HOME 도착", 30); ho.wait_for_timeout(2500)
        Z.check("P5 HOME 복귀 → (0,0), HOME 잠김", fr.locator("#home").is_disabled(), str(e.get("/api/nav/context").json()["current_pose"]))
        fr.locator("#mapbox").click(); ho.wait_for_timeout(700); Z.shot(ho, "P_big")
        br.close()
finally:
    for p in (E, A): p.terminate(); p.wait(10)
print(f"\n{sum(r[1] for r in Z.RES)}/{len(Z.RES)} PASS")
