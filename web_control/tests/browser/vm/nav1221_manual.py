"""NAV1221 4절 직접 보기 V1~V6 — 지시서의 터미널 1(run_unified_mock.sh)·터미널 2(combined_web.py, 8000) 그대로.

사용: python nav1221_manual.py REPO OUTDIR   (venv python, PYTHONPATH 는 스크립트가 설정)
버튼은 브라우저에서 사람이 누르듯 클릭만 한다(E 직접 API 호출 없음). 판정은 화면 글자 + A /v1 조회.
"""
import json, os, signal, subprocess, sys, tempfile, time
from pathlib import Path
import httpx
from playwright.sync_api import sync_playwright

REPO, OUT = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).expanduser()
OUT.mkdir(parents=True, exist_ok=True)
PC, PHONE = dict(width=1440, height=900), dict(width=780, height=360)
ENV = dict(os.environ, NAV_MAP_FILE=os.environ.get("NAV_MAP_FILE", str(Path.home() / "maps/classroom_20261218_r01/map.yaml")), NO_PROXY="127.0.0.1",
           PYTHONPATH=f"{REPO}/ros2_ws/src/mission_manager:{REPO}/web_control")
E = httpx.Client(base_url="http://127.0.0.1:8000", trust_env=False, timeout=10)
A = httpx.Client(base_url="http://127.0.0.1:18766", trust_env=False, timeout=5)
RES = []


def rec(k, ok, memo):
    RES.append((k, ok, memo)); print(("PASS " if ok else "FAIL ") + k + "  — " + memo, flush=True)


def wait(f, what, t=20):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            v = f()
            if v:
                return v
        except Exception:
            pass
        time.sleep(0.3)
    raise TimeoutError(what)


def txt(p, sel="body"):
    return p.locator(sel).inner_text()


def start_a(db, sc):
    log = open(Path(db).parent / f"a_{sc}_{int(time.time())}.log", "w")
    p = subprocess.Popen(["bash", "experiments/classroom_prep/dispatch/run_unified_mock.sh", str(db), sc],
                         cwd=REPO, env=ENV, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    wait(lambda: A.get("/v1/state").status_code == 200, "A 기동", 60)
    return p


def stop(p, sig=signal.SIGINT):
    if p and p.poll() is None:
        os.killpg(p.pid, sig)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL); p.wait(5)


def start_e():
    d = Path(tempfile.mkdtemp(prefix="v1221_e_"))
    p = subprocess.Popen([sys.executable, "experiments/classroom_prep/operator/combined_web.py",
                          "--database", str(d / "e.sqlite")], cwd=REPO, env=ENV,
                         stdout=open(d / "e.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
    wait(lambda: E.get("/api/config").status_code == 200, "E 기동", 30)
    wait(lambda: E.get("/api/nav/context").json().get("mode") == "MOCK", "E→A context", 30)
    return p


def adb():
    d = Path(tempfile.mkdtemp(prefix="v1221_a_")); return d / "a.sqlite"


def a_cmd(cid):
    return A.get(f"/v1/navigation/commands/{cid}").json()


def mine(p):
    return p.evaluate("P.mine && P.mine.id")


def run(sc, fn):
    db = adb(); a = start_a(db, sc); e = start_e()
    try:
        with sync_playwright() as pw:
            br = pw.chromium.launch()
            fn(br, db, a)
            br.close()
    except Exception as ex:
        rec(f"{sc} 예외", False, repr(ex)[:200])
    finally:
        stop(e, signal.SIGINT); stop(RUN["a"] if RUN.get("a") else a)
        RUN.clear()


RUN = {}


def v123(br, db, a):
    cfg = E.get("/api/nav/config").json()
    rec("V1", cfg.get("backend") == "a_http" and "18766" in str(cfg.get("a_url")), json.dumps(cfg, ensure_ascii=False))
    ph = br.new_page(viewport=PHONE); ph.goto("http://localhost:8000/navigate?test=1")
    wait(lambda: ph.locator("#go").is_enabled(), "이동 버튼")
    ph.locator("#go").click()
    c1 = wait(mine, "S1 ID") if False else wait(lambda: mine(ph), "S1 ID")
    wait(lambda: "이동 중" in txt(ph, "#where"), "이동 중 표시", 15)
    ph.screenshot(path=str(OUT / "V2_s1_moving_phone.png"))
    wait(lambda: "도착" in txt(ph, "#where"), "S1 도착 표시", 40)
    time.sleep(3)
    active = A.get("/v1/navigation/context").json().get("active_command_id")
    ph.screenshot(path=str(OUT / "V2_s1_arrived_phone.png"))
    rec("V2", "S1" in txt(ph, "#where") and active is None,
        f"where={txt(ph, '#where')!r} A active_command_id={active} A state={a_cmd(c1).get('state')}")
    wait(lambda: ph.locator("#home").is_enabled(), "HOME 버튼")
    ph.locator("#home").click()
    c2 = wait(lambda: mine(ph) if mine(ph) != c1 else None, "HOME ID")
    wait(lambda: "HOME" in txt(ph, "#where") and "도착" in txt(ph, "#where"), "HOME 도착", 40)
    ids = txt(ph, "#ids") if ph.locator("#ids").count() else ""
    ph.screenshot(path=str(OUT / "V3_home_arrived_phone.png"))
    rec("V3", c2 != c1 and a_cmd(c2).get("state") == "ARRIVED",
        f"S1 {c1[:8]} → HOME {c2[:8]}, A={a_cmd(c2).get('state')}, ids칸={ids.strip()[:80]!r}")


def v4(br, db, a):
    ph = br.new_page(viewport=PHONE); ph.goto("http://localhost:8000/navigate")
    pc = br.new_page(viewport=PC); pc.goto("http://localhost:8000/")
    wait(lambda: ph.locator("#go").is_enabled(), "이동 버튼")
    ph.locator("#go").click()
    c = wait(lambda: mine(ph), "ID")
    wait(lambda: ph.locator("#cancel").is_visible() and ph.locator("#cancel").is_enabled(), "취소 버튼", 15)
    ph.screenshot(path=str(OUT / "V4_hold_moving_phone.png"))
    ph.locator("#cancel").click()
    locked = ph.locator("#cancel").is_disabled() or not ph.locator("#cancel").is_visible()
    ph.evaluate("document.getElementById('cancel').click()")
    mid = txt(ph, "#where")
    ph.screenshot(path=str(OUT / "V4_canceling_phone.png"))
    wait(lambda: "재승인 대기" in txt(ph), "재승인 대기", 20)
    time.sleep(2)
    ph.screenshot(path=str(OUT / "V4_canceled_phone.png")); pc.screenshot(path=str(OUT / "V4_canceled_pc.png"))
    st = a_cmd(c)
    lock = txt(pc, "#run-lock") if pc.locator("#run-lock").is_visible() else ""
    rec("V4", locked and st.get("state") == "CANCELED" and pc.locator("#run-btn").is_disabled() and "재승인 대기" in lock,
        f"누른 즉시 잠김={locked}, 직후 where={mid!r}, 끝 where={txt(ph, '#where')!r}, A={st.get('state')}, PC='{lock}'")


def v5(br, db, a):
    ph = br.new_page(viewport=PHONE); ph.goto("http://localhost:8000/navigate")
    pc = br.new_page(viewport=PC); pc.goto("http://localhost:8000/")
    wait(lambda: ph.locator("#go").is_enabled(), "이동 버튼")
    ph.locator("#go").click(); t0 = time.monotonic()
    c = wait(lambda: mine(ph), "ID")
    seen_arrive, review_at, obs = False, None, []
    while time.monotonic() - t0 < 42:
        w, h = txt(ph, "#where"), txt(ph, "#here")
        if "도착" in w:
            seen_arrive = True
        if review_at is None and "관제" in w:
            review_at = round(time.monotonic() - t0, 1)
        if not obs or obs[-1][1:] != (w, h):
            obs.append((round(time.monotonic() - t0, 1), w, h))
        if abs(time.monotonic() - t0 - 15) < 0.6:
            ph.screenshot(path=str(OUT / "V5_lost_15s_phone.png"))
        time.sleep(0.5)
    ph.screenshot(path=str(OUT / "V5_review_phone.png")); pc.screenshot(path=str(OUT / "V5_review_pc.png"))
    st = a_cmd(c)
    lock = txt(pc, "#run-lock") if pc.locator("#run-lock").is_visible() else ""
    rec("V5", not seen_arrive and review_at is not None and st.get("state") == "REVIEW" and "관제 확인 대기" in lock,
        f"도착표시={seen_arrive}, REVIEW 표시 {review_at}s, A={st.get('state')}, PC='{lock}', 변화={obs}")


def v6(br, db, a):
    pc = br.new_page(viewport=PC); pc.goto("http://localhost:8000/")
    wait(lambda: pc.locator("#job-form [type=submit]").is_enabled(), "주문 버튼")
    pc.locator("#job-form [type=submit]").click()
    wait(lambda: pc.locator("#run-btn").is_enabled(), "실행 버튼", 20)
    pc.locator("#run-btn").click()
    wait(lambda: A.get("/v1/state").json().get("run_authorized") or "운행" in txt(pc, "#run-state"), "실행", 15)
    time.sleep(2)
    pc.screenshot(path=str(OUT / "V6_running_pc.png"))
    stop(a)                                                          # 터미널 1 Ctrl+C
    RUN["a"] = start_a(db, "hold")                                   # 같은 $A_DB
    st = A.get("/v1/state").json()
    wait(lambda: E.get("/api/state").json()["a_state"].get("recovery_required") is True, "E 반영", 15)
    pc.reload(); time.sleep(3)
    ho = br.new_page(viewport=PHONE); ho.goto("http://localhost:8000/handoff")
    nv = br.new_page(viewport=PHONE); nv.goto("http://localhost:8000/navigate")
    time.sleep(3)
    for p, n in ((pc, "V6_restart_pc"), (ho, "V6_restart_handoff_phone"), (nv, "V6_restart_navigate_phone")):
        p.screenshot(path=str(OUT / f"{n}.png"))
    ban, rob = txt(pc, "#recovery-banner"), txt(pc, "#robot-text")
    hb, here = txt(ho), txt(nv, "#here")
    ok = ("재시작" in ban and "위치 미확인" in ban and "로봇 위치 미확인" in rob and pc.locator("#run-btn").is_disabled()
          and "운행 멈춤 · 로봇 위치 미확인" in hb and here == "위치 미확인" and nv.locator("#go").is_disabled())
    rec("V6", ok, f"A recovery_required={st.get('recovery_required')} robot={'robot' in st}; 배너={ban[:70]!r}; 지도아래={rob[:40]!r}; "
        f"실행잠김={pc.locator('#run-btn').is_disabled()}; handoff 멈춤문구={'운행 멈춤 · 로봇 위치 미확인' in hb}; navigate here={here!r}")


if __name__ == "__main__":
    for sc, fn in (("arrive", v123), ("hold", v4), ("lost-result", v5), ("hold", v6)):
        run(sc, fn)
    print(json.dumps(RES, ensure_ascii=False, indent=1))
