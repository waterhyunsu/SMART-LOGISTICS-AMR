"""물류 실행 중 합성 위치 유실(#56 stale pose) → E 화면. 재시작(robot 없음)과 구분되는지 본다."""
import json, os, signal, subprocess, sys, tempfile, time
from pathlib import Path
TOOLS = Path(__file__).resolve().parents[3] / "tools" / "classroom"   # 강의실 지도 시험 도구 (지도는 ~/maps, 저장소 밖)
import httpx
from playwright.sync_api import sync_playwright
REPO, OUT = Path(sys.argv[1]), Path(sys.argv[2]); OUT.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1", PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
A = httpx.Client(base_url="http://127.0.0.1:18766", trust_env=False, timeout=5)
E = httpx.Client(base_url="http://127.0.0.1:8000", trust_env=False, timeout=10)
def wait(f, w, t=30):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            v = f()
            if v: return v
        except Exception: pass
        time.sleep(0.3)
    raise TimeoutError(w)
d = Path(tempfile.mkdtemp(prefix="stale_"))
a = subprocess.Popen(["bash", str(TOOLS / "stale_unified.sh"), str(REPO), str(d / "a.sqlite"), "arrive"],
                     stdout=open(d / "a.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
wait(lambda: A.get("/v1/state").status_code == 200, "A")
e = subprocess.Popen([sys.executable, "experiments/classroom_prep/operator/combined_web.py", "--database", str(d / "e.sqlite")],
                     cwd=REPO, env=ENV, stdout=open(d / "e.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
try:
    wait(lambda: E.get("/api/nav/context").json().get("mode") == "MOCK", "E")
    with sync_playwright() as pw:
        br = pw.chromium.launch()
        pc = br.new_page(viewport=dict(width=1440, height=900)); pc.goto("http://localhost:8000/")
        wait(lambda: pc.locator("#job-form [type=submit]").is_enabled(), "주문")
        pc.locator("#job-form [type=submit]").click()
        wait(lambda: pc.locator("#run-btn").is_enabled(), "실행")
        pc.locator("#run-btn").click()
        wait(lambda: A.get("/v1/state").json().get("current_goal"), "운행 시작")
        print("운행 중 robot:", "robot" in A.get("/v1/state").json())
        os.kill(a.pid, signal.SIGUSR1)                          # 합성 위치만 오래되게
        st = wait(lambda: (lambda s: s if s.get("recovery_required") else None)(A.get("/v1/state").json()), "recovery", 20)
        os.kill(a.pid, signal.SIGUSR2)                          # 위치 다시 들어옴 (자동 재개 없어야)
        time.sleep(4)
        st2 = A.get("/v1/state").json(); ctx = A.get("/v1/navigation/context").json()
        print("A 잠금 시:", json.dumps({k: st.get(k) for k in ("recovery_required", "ready", "run_authorized")}), "robot" in st)
        print("A 복구 뒤:", json.dumps({k: st2.get(k) for k in ("recovery_required", "ready", "run_authorized")}), "robot" in st2, "ctx pose", ctx.get("current_pose") is not None, ctx.get("blocked_reason"))
        pc.reload(); time.sleep(3)
        ho = br.new_page(viewport=dict(width=780, height=360)); ho.goto("http://localhost:8000/handoff")
        nv = br.new_page(viewport=dict(width=780, height=360)); nv.goto("http://localhost:8000/navigate")
        time.sleep(3)
        for p, n in ((pc, "S_pc"), (ho, "S_handoff"), (nv, "S_navigate")): p.screenshot(path=str(OUT / f"{n}.png"))
        print("PC 배너:", pc.locator("#recovery-banner").inner_text()[:200].replace("\n", " "))
        print("PC 지도아래:", pc.locator("#robot-text").inner_text())
        print("PC 실행잠김:", pc.locator("#run-btn").is_disabled(), "| 상단:", pc.locator("#attention").inner_text()[:80])
        print("인계:", ho.locator("body").inner_text()[:160].replace("\n", " / "))
        print("무적재 here:", nv.locator("#here").inner_text(), "| where:", nv.locator("#where").inner_text(), "| lock:", nv.locator("#lockline").inner_text(), "| go:", nv.locator("#go").is_disabled())
        br.close()
finally:
    e.send_signal(signal.SIGINT); e.wait(10)
    os.killpg(a.pid, signal.SIGINT); a.wait(15)
