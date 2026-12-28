"""무적재 화면의 물류 운행·적재함 칸: 운행 단계별 표시·화면 크기."""
import sys, time
sys.argv = [sys.argv[0], sys.argv[1]]
sys.path.insert(0, __import__("os").path.dirname(__file__))
import nav1218_z as Z
from playwright.sync_api import sync_playwright

def run(br):
    p = Z.Pair("arrive")
    try:
        ph = br.new_page(viewport=Z.PHONE); ph.goto(p.url("/navigate")); ph.wait_for_timeout(2500)
        Z.check("O1 주문 없음: '물류 운행 없음'·두 칸 비어 있음", "운행 없음" in ph.locator("#trip").inner_text()
                and ph.locator(".slot.empty").count() == 2, Z.txt(ph, "trip", "slots"))
        m = p.e.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()["mission_id"]
        p.e.post("/api/job-requests", json={"pickup": "DROP_1", "dropoff": "HOME"})
        ph.wait_for_timeout(2500)
        Z.check("O2 주문 2건 · 관제 실행 전", "주문 2건" in ph.locator("#trip").inner_text(), Z.txt(ph, "trip"))
        time.sleep(1); p.e.post("/api/mission/run", json={"mission_id": m})
        seen, sizes_bad = [], []
        ho = br.new_page(viewport=Z.PHONE); ho.goto(p.url("/handoff")); ho.wait_for_timeout(1500)
        end = time.monotonic() + 150
        while time.monotonic() < end and p.a()["mission_status"] != "completed":
            t = Z.txt(ph, "trip", "slots")
            if not seen or seen[-1] != t:
                seen.append(t); Z.shot(ph, f"O_step{len(seen)}")
            b = ho.locator("#btn")
            if b.is_visible() and not b.is_disabled():
                ph.wait_for_timeout(1200); t = Z.txt(ph, "trip", "slots")
                if seen[-1] != t: seen.append(t); Z.shot(ph, f"O_step{len(seen)}")
                b.click(); ho.wait_for_timeout(1500)
            time.sleep(.3)
        ph.wait_for_timeout(2500); seen.append(Z.txt(ph, "trip", "slots")); Z.shot(ph, "O_done")
        for s in seen: Z.observe("O3 표시", s)
        j = " ".join(seen)
        Z.check("O3 가는 곳·할 일·칸 감지 표시", "PICKUP_1" in j and "도착하면 1번 칸 적재" in j and "적재 확인 대기" in j
                and "감지됨" in j and "하역 확인 대기" in j and "운행 끝" in seen[-1], "")
        for w, h in [(780, 360), (780, 300), (740, 340), (360, 780), (1280, 720)]:
            pg = br.new_page(viewport=dict(width=w, height=h)); pg.goto(p.url("/navigate")); pg.wait_for_timeout(2000)
            ov = pg.evaluate("document.documentElement.scrollWidth > innerWidth + 1")
            bx = pg.locator("#slots").bounding_box(); gb = pg.locator("#go").bounding_box()
            vov = h < 600 and w > h and (bx["y"] + bx["height"] > h + 1 or gb["y"] + gb["height"] > h + 1)
            if ov or vov: sizes_bad.append(f"{w}x{h} 가로={ov} 아래넘침={vov}")
            Z.shot(pg, f"O_size_{w}x{h}"); pg.close()
        Z.check("O4 화면 크기 5종 넘침 없음", not sizes_bad, str(sizes_bad))
    finally:
        p.down()

with sync_playwright() as pw:
    br = pw.chromium.launch(); run(br); br.close()
print(f"\n{sum(r[1] for r in Z.RES)}/{len(Z.RES)} PASS")
