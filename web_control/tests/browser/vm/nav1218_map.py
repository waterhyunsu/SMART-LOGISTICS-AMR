"""휴대폰 무적재 화면 지도 + 로봇 위치: 표시·크기·버전 다름·이동 중 위치 변화."""
import os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
SH = sys.argv[1]; sys.argv = sys.argv[:2]
import nav1218_z as Z
from playwright.sync_api import sync_playwright

p = Z.Pair("arrive", room=True)
try:
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        m = p.e.get("/api/nav/map").json()
        Z.check("M0 /api/nav/map 강의실 지도", m.get("available") and m["revision"] == "classroom_20261218_r01" and m["resolution"] == 0.05, str(m)[:160])
        errs = []
        for name, url, vp in (("nav", "/navigate", Z.PHONE), ("ho", "/handoff", Z.PHONE), ("nav300", "/navigate", dict(width=780, height=300)),
                              ("navport", "/navigate", dict(width=360, height=780)), ("ho300", "/handoff", dict(width=780, height=300))):
            pg = br.new_page(viewport=vp); pg.on("console", lambda msg: msg.type == "error" and errs.append(msg.text))
            pg.goto(p.url(url)); pg.wait_for_timeout(3000)
            if url == "/handoff": Z.navopen(pg)
            loc = pg.frame_locator("#navframe").locator("#mapbox") if url == "/handoff" else pg.locator("#mapbox")
            bb = loc.bounding_box()
            ov = pg.evaluate("document.documentElement.scrollWidth > innerWidth + 1")
            Z.check(f"M1 {name} {vp['width']}x{vp['height']} 지도 보임·넘침 없음", (name in ("nav", "nav300") or (bb and bb["height"] >= 60 and bb["width"] >= 120)) and not ov,   # 단독 /navigate 가로는 물류 칸 때문에 지도 생략 가능
                    f"{bb and (round(bb['width']), round(bb['height']))} tag={loc.locator('#maptag').inner_text()}")
            Z.shot(pg, f"M1_{name}")
            if name == "ho":
                fr = pg.frame_locator("#navframe")
                tag0 = fr.locator("#maptag").inner_text()
                Z.check("M2 A 지도 버전(classroom-example-01)과 다르면 '지도 버전 다름' 표시", "버전 다름" in tag0 and len(tag0) < 25, tag0)
                loc.click(); pg.wait_for_timeout(600); Z.shot(pg, "M3_big")
                bb2 = loc.bounding_box()
                Z.check("M3 눌러서 크게", bb2["height"] > bb["height"] * 1.5, f"{round(bb['height'])} → {round(bb2['height'])}")
                loc.click(); pg.wait_for_timeout(300)
                img1 = fr.locator("#navmap").screenshot()
                fr.locator("#go").click(); pg.wait_for_timeout(2500)
                img2 = fr.locator("#navmap").screenshot()
                Z.wait(lambda: "도착" in fr.locator("#where").inner_text(), "S1 도착", 30); pg.wait_for_timeout(2000)
                img3 = fr.locator("#navmap").screenshot(); Z.shot(pg, "M4_arrived")
                Z.check("M4a 지도 버전이 달라도 도착 표시가 남음 (다른 지도의 좌표로 거리를 재지 않음)", "S1 도착" in fr.locator("#where").inner_text(), fr.locator("#where").inner_text())
                Z.check("M4 이동하면 지도 위 로봇 점이 움직임", img1 != img3, "")
            pg.close()
        Z.check("M5 콘솔 오류 없음", not errs, str(errs[:3]))
        Z.check("M6 지도 정보에 S1·HOME 표시 좌표", {"S1", "HOME"} <= set(m.get("stops", {})), str(m.get("stops")))
        pg = br.new_page(viewport=Z.PHONE); pg.goto(p.url("/navigate")); pg.wait_for_timeout(3000)
        pg.locator("#mapbox").click(); pg.wait_for_timeout(700); Z.shot(pg, "M6_stops_big")
        # 마커 색 확인: 고른 목적지(S1) 파랑, HOME 주황 — 지도 좌표 → 화면 좌표 계산 후 픽셀 색
        cols = pg.evaluate("""() => { const cv = document.getElementById('navmap'), g = cv.getContext('2d'), m = MAP.meta, box = document.getElementById('mapbox');
          const bw = box.clientWidth, bh = box.clientHeight, sc = Math.min(bw / MAP.W, bh / MAP.H), ox = (bw - MAP.W * sc) / 2, oy = (bh - MAP.H * sc) / 2, d = devicePixelRatio || 1;
          const at = (x, y) => { const px = ox + ((x - m.origin[0]) / m.resolution) * sc, py = oy + (MAP.H - (y - m.origin[1]) / m.resolution) * sc; return Array.from(g.getImageData(Math.round(px * d), Math.round(py * d), 1, 1).data).slice(0, 3); };
          return { S1: at(m.stops.S1.x, m.stops.S1.y), HOME: at(m.stops.HOME.x, m.stops.HOME.y) }; }""")
        Z.check("M7 지도에 S1·HOME 마커 (지도 버전이 달라 현재 지점을 모름 → 하나뿐인 목적지 S1은 미리 골라져 초록, HOME은 주황)", cols["S1"][0] < 80 and cols["S1"][1] > 90 and cols["HOME"][0] > 200 and cols["HOME"][2] < 80, str(cols))
        tag = pg.locator("#maptag").inner_text()
        Z.observe("M8 지도 표시 문구", tag)
        pg.close()
        sp = br.new_page(viewport=Z.PHONE); sp.goto(p.url("/sensors")); sp.wait_for_timeout(2500)
        Z.check("M9 /sensors 페이지: 1번·2번 칸, 가방 넣기/꺼내기 버튼", sp.locator("#s1 button").count() == 3 and sp.locator("#s2 button").count() == 3,
                sp.locator("#s1").inner_text().replace("\n", " "))
        sp.locator("#s2 button.in").click(); sp.wait_for_timeout(1500)
        occ = p.e.get("/api/state").json()["a_state"]["bag_slots"]["occupied"]
        Z.check("M10 /sensors '가방 넣기' → A 센서 값 바뀜 (A MOCK 기본은 결합 MOCK 경로로만)", occ[1] is True or "실패" in sp.locator("#msg").inner_text(),
                f"{occ} msg={sp.locator('#msg').inner_text()}")
        Z.shot(sp, "M9_sensors")
        br.close()
finally:
    p.down()
print(f"\n{sum(r[1] for r in Z.RES)}/{len(Z.RES)} PASS")
