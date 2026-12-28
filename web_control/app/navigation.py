"""E · 강의실 무적재 이동 (현재 위치 → S1, HOME 별도). 기준: docs/REAL_NAVIGATION_API.md v1 [초안-팀합의필요].

브라우저 → E(이 경로들) → A /v1/navigation/*. 지금은 A의 로컬 MOCK(navigation_mock.py)만 연결한다.
연결 대상 (NAV_MODE, 기본 AUTO)
  AUTO  물류가 A HTTP(HttpMissionClient)를 쓰면 무적재도 **같은 A 서버**(/v1/navigation/*)로 보낸다 — 두 작업이 한 장부로 점유 판정
        (A1_MOCK.md 통합 MOCK). 물류가 E 단독 MOCK 이면 E 내부 MOCK(navigation_mock.py)
  MOCK  E 내부 MOCK 고정        A  A HTTP 고정 (물류 주소, 없으면 NAV_A_URL)        그 밖(REAL 등)  이 화면만 잠금
실차·ROS·Nav2 에는 연결하지 않는다. 화면 모드는 MOCK 이며 A 응답 mode 가 다르면 화면이 잠근다.

E가 하는 일
  - 사용자 조작 하나에 명령 ID 하나 (브라우저가 UUID 를 만들어 보냄). A에 보내기 **전에** SQLite 에 저장
  - 요청은 command_id · waypoint_id · map_revision 세 필드만 A에 전달 (위치·승인·속도·UUID·도착은 받지 않음)
  - A 응답의 HTTP 상태와 본문을 그대로 브라우저에 전달. 결과를 모르면 503 unconfirmed/result_unknown
  - 상태를 확정하지 않는다. 화면에는 A가 준 영수증만 표시한다
기존 물류 경로(/api/state, /api/job-requests, /api/handoffs …)와 섞지 않는다. 404 는 입력 오류가 아니라 '기록 확인 안 됨'.
"""
import asyncio
import json
import logging
import math
import os
import uuid
from pathlib import Path
from urllib.parse import quote

import httpx

from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse

from .db import now
from .navigation_mock import MAP as MOCK_REVISION, POSES as MOCK_POSES
from .navigation_mock import ID_RE, MockNavigationA, NavUnknown

SCHEMA = """
CREATE TABLE IF NOT EXISTS nav_commands (
    command_id   TEXT PRIMARY KEY,   -- E가 사용자 조작마다 발급 (재전송·조회에 그대로)
    waypoint_id  TEXT NOT NULL,
    map_revision TEXT NOT NULL,
    http_status  INTEGER,            -- A의 마지막 응답 (NULL = 아직 결과 모름)
    state        TEXT,               -- A 영수증 state (표시용 사본, 확정 아님)
    revision     INTEGER,
    reason       TEXT,               -- 거절·오류 사유
    attempts     INTEGER NOT NULL DEFAULT 0,
    created_at   TEXT NOT NULL,
    updated_at   TEXT NOT NULL
)
"""
UNKNOWN = {"error": "unconfirmed", "reason": "result_unknown"}
log = logging.getLogger(__name__)
# 강의실 지도·지점은 비공개 자료라 저장소에 두지 않는다. 로컬 파일을 NAV_MAP_FILE 로 줄 때만 표시 (예: ~/maps/classroom_20261218_r01/map.yaml)
DEFAULT_NAV_MAP = Path("/nonexistent")
NAV_TIMEOUT = float(os.getenv("NAV_TIMEOUT", "3"))


EXAMPLES = Path(__file__).resolve().parent.parent.parent / "experiments" / "classroom_prep" / "operator" / "examples.json"
INVALID = {"invalid_id", "invalid_request"}


def examples_v1(path: Path = EXAMPLES) -> list[dict]:
    """기존 13건(operator/examples.json)을 v1 HTTP 모양으로: 거절 → 409/422 오류, 영수증 → revision 추가.
    revision 은 명령별로 1부터, 상태가 바뀔 때만 늘린다 (같은 상태 재조회는 유지)."""
    import json
    raw = json.loads(path.read_text(encoding="utf-8"))["examples"]
    last: dict[str, tuple[str, int]] = {}
    out = []
    for i, ex in enumerate(raw, 1):
        resp = ex["response"]
        if "rejected" in resp:
            reason = resp["rejected"]
            http, body = (422, {"error": "invalid_input", "reason": reason}) if reason in INVALID \
                else (409, {"error": "conflict", "reason": reason})
            cid = ex["request"]["command_id"]
        else:
            cid = resp["command_id"]
            st, rev = last.get(cid, (None, 0))
            rev = rev if st == resp["state"] else rev + 1
            last[cid] = (resp["state"], rev)
            http, body = 200, {**resp, "revision": rev}
        out.append({"no": i, "kind": "submit" if "request" in ex else "get", "command_id": cid,
                    "request": ex.get("request"), "label": ex.get("example"), "http": http, "body": body})
    return out


class HttpNavigationClient:
    """A /v1/navigation/* HTTP 클라이언트. (HTTP 상태, 본문)을 그대로 돌려준다.
    계약에 있는 응답(200 영수증·context, 404·409·422 {error, reason})만 전달하고, 시간 초과·연결 실패·5xx·
    JSON 이 아닌 본문(무적재 경로가 없는 서버의 404 등)은 결과 미확인(NavUnknown → E 503)으로 바꾼다."""

    def __init__(self, base_url: str, timeout: float = NAV_TIMEOUT, transport: httpx.AsyncBaseTransport | None = None):
        self.base_url = base_url.rstrip("/")
        self._http = httpx.AsyncClient(base_url=self.base_url, timeout=timeout, transport=transport, trust_env=False)

    async def stop(self):
        await self._http.aclose()

    async def _req(self, method: str, path: str, body=None):
        try:
            if body is None:
                r = await self._http.request(method, path)
            else:
                r = await self._http.request(method, path, json=body)
        except httpx.HTTPError as e:
            raise NavUnknown(f"{type(e).__name__}") from e
        try:
            data = r.json()
        except ValueError:
            data = None
        if not isinstance(data, dict):
            raise NavUnknown(f"HTTP {r.status_code} 본문 미확인")
        if r.status_code == 200:
            return 200, data
        if r.status_code in (404, 409, 422) and isinstance(data.get("reason"), str) and isinstance(data.get("error"), str):
            return r.status_code, data
        raise NavUnknown(f"HTTP {r.status_code} {data.get('reason', '')}")

    async def context(self):
        return await self._req("GET", "/v1/navigation/context")

    async def submit(self, body):
        return await self._req("POST", "/v1/navigation/commands", body)

    async def get(self, cid):
        return await self._req("GET", f"/v1/navigation/commands/{quote(str(cid), safe='')}")

    async def cancel(self, cid):
        return await self._req("POST", f"/v1/navigation/commands/{quote(str(cid), safe='')}/cancel")


TERMINAL = ("ARRIVED", "FAILED", "CANCELED", "CLOSED_UNCONFIRMED")


def cargo_view(last):
    """적재함에 짐이 남았는지 (무적재 이동 화면 잠금용, E 화면 판단 — A 거절 아님).

    짐 있음 = 적재를 마쳤는데 하역하지 않은 주문이 있거나, 칸 센서·칸 배정에 짐이 있음. 센서 값을 모르면 unknown.
    물류 A 상태를 못 받았으면 known=False (무적재 쪽 잠금은 A 응답·연결 잠금이 맡는다).
    """
    if not last or not last[0] or not isinstance(last[1], dict):
        return {"known": False, "loaded": False, "unknown": False, "slots": []}
    a = last[1]
    steps = [s for s in (a.get("steps") or []) if isinstance(s, dict)]
    done = {(s.get("job_id"), s.get("kind")) for s in steps if s.get("status") == "completed"}
    onboard = sorted({j for j, k in done if k == "PICKUP" and (j, "DROPOFF") not in done})
    b = a.get("bag_slots") if isinstance(a.get("bag_slots"), dict) else None
    occ = list(b.get("occupied") or []) if b else []
    jobs = list(b.get("jobs") or []) if b else []
    slots = [n + 1 for n in range(max(len(occ), len(jobs)))
             if (n < len(occ) and occ[n] is True) or (n < len(jobs) and jobs[n])]
    return {"known": True, "loaded": bool(onboard or slots), "unknown": any(v is None for v in occ),
            "slots": slots, "onboard_jobs": onboard}


def register_navigation(app: FastAPI, db, static_dir: Path, logistics_busy=lambda: False, nav_mode: str | None = None,
                        client=None, logistics_url: str | None = None):
    """기존 관제 앱에 무적재 이동 경로를 붙인다. client 를 주면 그것을 쓴다 (시험용).
    logistics_url: 물류가 쓰는 A HTTP 주소 (AUTO 에서 같은 A 서버로 보내기 위함)."""
    nav_mode = (nav_mode or os.getenv("NAV_MODE", "AUTO")).upper()
    if client is None:
        a_url = logistics_url or os.getenv("NAV_A_URL")
        if nav_mode == "MOCK" or (nav_mode == "AUTO" and not logistics_url):
            client = MockNavigationA(logistics_busy=logistics_busy)
        elif nav_mode in ("AUTO", "A") and a_url:
            client = HttpNavigationClient(a_url)
    if isinstance(client, MockNavigationA):
        client.logistics_busy = logistics_busy   # 시험용으로 넣은 MOCK 도 같은 기체 점유 검사를 쓴다
    backend = "a_http" if isinstance(client, HttpNavigationClient) else "e_mock" if client else None
    db.execute(SCHEMA)
    # 이 E DB 의 고유 ID: 휴대폰이 저장한 요청 번호가 다른 DB(새로 띄운 서버)에서 만든 것인지 가린다
    db.execute("CREATE TABLE IF NOT EXISTS nav_meta (k TEXT PRIMARY KEY, v TEXT NOT NULL)")
    db.execute("INSERT OR IGNORE INTO nav_meta (k, v) VALUES ('store_id', ?)", (uuid.uuid4().hex,))
    store_id = db.one("SELECT v FROM nav_meta WHERE k='store_id'")["v"]
    app.state.nav = client

    def record(cid, status, body):
        if not isinstance(cid, str) or not ID_RE.match(cid):   # 숫자·배열 ID 도 기록만 건너뛴다 (A 응답은 그대로 전달)
            return
        st = body.get("state") if status == 200 else None
        db.execute("UPDATE nav_commands SET http_status=?, state=COALESCE(?, state), revision=COALESCE(?, revision), "
                   "reason=?, updated_at=? WHERE command_id=? AND (revision IS NULL OR ? IS NULL OR revision <= ?)",
                   (status, st, body.get("revision") if st else None, None if status == 200 else body.get("reason"),
                    now(), cid, body.get("revision") if st else None, body.get("revision") if st else None))

    async def call(fn, *args):
        if client is None or fn is None:
            return 503, {"error": "unavailable", "reason": "navigation_api_unavailable"}
        try:
            return await asyncio.wait_for(fn(*args), NAV_TIMEOUT)
        except (NavUnknown, asyncio.TimeoutError):
            return 503, dict(UNKNOWN)

    # ------------------------------------------------------------ PC 관제용 요약 (물류 '미션 실행 요청' 잠금 판단)
    # 무적재 명령이 A 의 활성 명령이거나, E 가 보낸 명령의 결과가 아직 불확실하면 잠근다 (A1_MOCK.md 2절).
    # 최종 판정은 A: 잠금은 화면용이고 /api/mission/run 은 그대로 A 에 전달한다 (직접 요청 시 A 가 거절).
    app.state.nav_summary = {"available": client is not None, "checked": False, "active_command_id": None,
                             "blocked_reason": None, "uncertain": [], "lock": None}

    async def nav_refresh():
        if client is None:
            return app.state.nav_summary
        sm = {"available": True, "checked": False, "active_command_id": None, "blocked_reason": None,
              "uncertain": [], "lock": None, "a_ok": False}
        st, ctx = await call(client.context)
        if st == 200:
            sm.update(checked=True, a_ok=True, active_command_id=ctx.get("active_command_id"),
                      blocked_reason=ctx.get("blocked_reason"))
        # E 가 보냈는데 끝나지 않은 명령: 다시 조회해 기록을 맞춘다. 404·503 은 불확실로 남김 (잠금 유지)
        rows = db.all("SELECT command_id, http_status, state FROM nav_commands WHERE "
                      "(http_status IS NULL) OR (http_status = 200 AND (state IS NULL OR state NOT IN "
                      f"({','.join('?' * len(TERMINAL))}))) OR http_status = 404 ORDER BY created_at DESC LIMIT 5", TERMINAL)
        for r in rows:
            gs, body = await call(client.get, r["command_id"])
            if gs != 503:
                record(r["command_id"], gs, body)
            done = gs == 200 and body.get("state") in TERMINAL or gs in (409, 422)
            if gs == 200 and r["command_id"] == sm["active_command_id"]:
                sm["active_state"] = body.get("state")   # REVIEW 면 PC 에 '관제 확인 대기'로 보이기 위해
            if not done:
                sm["uncertain"].append(r["command_id"])
        # 취소·실패로 끝난 무적재는 A 확인 전까지 점유를 풀지 않는다 (active 는 비지만 not_ready) — PC 도 잠금
        last = db.one("SELECT command_id, state FROM nav_commands WHERE state IS NOT NULL ORDER BY updated_at DESC LIMIT 1")
        if sm["active_command_id"]:
            sm["lock"] = "nav_active"
        elif sm["uncertain"]:
            sm["lock"] = "nav_unconfirmed"
        elif last and last["state"] in ("FAILED", "CANCELED") and sm["blocked_reason"] == "not_ready":
            sm["lock"], sm["last_command_id"] = "nav_needs_approval", last["command_id"]
        # 과거 도착 영수증에 재접속 시점의 좌표를 붙이지 않는다.
        # 같은 지도에 등록된 지점과 현재 위치가 일치할 때만 공유한다.
        sm["arrival"] = None
        if nav_map and st == 200 and not sm["lock"] and ctx.get("current_pose"):
            newest = db.one("SELECT command_id, waypoint_id, state, map_revision FROM nav_commands "
                            "WHERE http_status = 200 ORDER BY created_at DESC, rowid DESC LIMIT 1")
            if (newest and newest["state"] == "ARRIVED"
                    and newest["map_revision"] == ctx.get("map_revision") == nav_map["revision"]):
                stop = nav_map.get("stops", {}).get(newest["waypoint_id"])
                pose = ctx["current_pose"]
                if stop and math.hypot(pose["x_m"] - stop["x"], pose["y_m"] - stop["y"]) <= 0.3:
                    sm["arrival"] = {"command_id": newest["command_id"], "waypoint_id": newest["waypoint_id"],
                                     "x_m": stop["x"], "y_m": stop["y"], "map_revision": newest["map_revision"]}
        app.state.nav_summary = sm
        return sm

    app.state.nav_refresh = nav_refresh

    def reply(status, body):
        return JSONResponse(body, status_code=status, headers={"Cache-Control": "no-store"})

    @app.get("/navigate", include_in_schema=False)
    async def navigate_page():
        """무적재 이동 화면 (PC·휴대폰 가로 780×360)."""
        return FileResponse(static_dir / "navigate.html")

    @app.get("/api/nav/summary")
    async def nav_summary_api():
        # 화면이 다른 단말·직접 API 로 보낸 결과 미확인 명령을 알 수 있게 E 요약을 그대로 준다 (A 계약 밖, E 내부용)
        sm = dict(getattr(app.state, "nav_summary", None) or {})
        sm["uncertain_rows"] = [db.one("SELECT command_id, waypoint_id, map_revision, http_status FROM nav_commands WHERE command_id=?", (c,))
                                for c in sm.get("uncertain", [])]
        sm["cargo"] = cargo_view(getattr(app.state, "last_a", None))
        return sm

    # 휴대폰 무적재 화면 배경 지도 (표시 전용). NAV_MAP_FILE: Nav2 map yaml. 기본: config/maps 의 강의실 지도, "" 이면 끔.
    # 지도 버전 이름: NAV_MAP_REVISION 또는 yaml 이 든 폴더 이름. A 가 알려 주는 map_revision 과 다르면 화면이 위치를 흐리게 표시
    nav_map = None
    map_path = os.getenv("NAV_MAP_FILE", str(DEFAULT_NAV_MAP) if DEFAULT_NAV_MAP.is_file() else "")
    if client is not None and map_path:
        from .main import map_config   # 같은 읽기 규칙 (PC 지도와 동일)
        try:
            nav_map = map_config(map_path)
            nav_map["revision"] = os.getenv("NAV_MAP_REVISION") or Path(map_path).resolve().parent.name
            # 목적지 표시 좌표 (선택): NAV_STOPS_FILE 또는 지도 옆 stops.json
            stops_path = Path(os.getenv("NAV_STOPS_FILE") or Path(map_path).resolve().parent / "stops.json")
            if stops_path.is_file():
                raw = json.loads(stops_path.read_text(encoding="utf-8"))
                nav_map["stops"] = {k: {"x": float(v["x"]), "y": float(v["y"])} for k, v in raw.get("stops", {}).items()}
                nav_map["stops_source"] = str(raw.get("source", stops_path.name))
        except Exception as exc:   # 지도 파일 문제로 무적재 이동 자체가 죽지 않게 — 지도만 끈다
            log.warning("무적재 지도를 읽지 못함 (%s): %s", map_path, exc)
            nav_map = None

    @app.get("/api/nav/map")
    def nav_map_meta():
        if nav_map is None:
            return {"available": False}
        return {"available": True, "image_url": "/api/nav/map/image", "revision": nav_map["revision"],
                "stops": nav_map.get("stops", {}), "stops_source": nav_map.get("stops_source"),
                **{k: nav_map[k] for k in ("resolution", "origin", "negate", "occupied_thresh", "free_thresh")}}

    @app.get("/api/nav/map/image")
    def nav_map_image():
        if nav_map is None:
            return JSONResponse({"error": "not_found"}, status_code=404)
        return FileResponse(nav_map["image"], media_type="image/x-portable-graymap")

    # E 단독 MOCK은 배경 지도 없이도 자체 가상 지점을 대조할 수 있다.
    # 연동 A는 같은 버전 문자열을 쓰더라도 좌표가 다를 수 있어 이 값을 쓰지 않는다.
    mock_map = None
    if isinstance(client, MockNavigationA) and not map_path:
        mock_map = {"revision": MOCK_REVISION,
                    "stops": {k: {"x": p["x_m"], "y": p["y_m"]} for k, p in MOCK_POSES.items()}}

    @app.get("/api/nav/config")
    def nav_config():
        # nav_mode: 화면이 기대하는 A 응답 모드 (지금은 MOCK 만). backend: 연결 대상
        return {"nav_mode": "MOCK", "available": client is not None, "mock": isinstance(client, MockNavigationA), "store_id": store_id,
                "backend": backend, "a_url": getattr(client, "base_url", None), "mock_map": mock_map}

    @app.get("/api/nav/context")
    async def nav_context():
        return reply(*await call(getattr(client, 'context', None)))

    @app.post("/api/nav/commands")
    async def nav_submit(request: Request):
        if client is None:
            return reply(503, {"error": "unavailable", "reason": "navigation_api_unavailable"})
        try:
            body = await request.json()
        except Exception:
            return reply(422, {"error": "invalid_input", "reason": "invalid_request"})
        # 짐이 실린 채 무적재 이동 금지 [E 거절]: 화면 잠금을 우회한 직접 요청도 A 로 보내지 않는다.
        # A 가 이미 막고 있는 상황(물류 점유·준비 전 등)이면 A 판정을 그대로 받는다.
        well_formed = isinstance(body, dict) and set(body) == {"command_id", "waypoint_id", "map_revision"} \
            and all(isinstance(body[k], str) for k in body)
        cargo = cargo_view(getattr(app.state, "last_a", None))
        if well_formed and cargo["known"] and (cargo["loaded"] or cargo["unknown"]):   # 형식 오류는 A 의 422 를 그대로 (짐 검사보다 먼저)
            cst, cctx = await call(getattr(client, "context", None))
            if not (cst == 200 and cctx.get("blocked_reason")):
                return reply(409, {"error": "conflict", "reason": "cargo_on_board" if cargo["loaded"] else "cargo_unknown"})
        # 세 필드만 그대로 전달 (E가 다른 값을 더하지 않음). 형식 검사도 A가 한다 — E는 저장할 수 있을 때만 저장
        if isinstance(body, dict) and set(body) == {"command_id", "waypoint_id", "map_revision"} \
                and all(isinstance(body[k], str) for k in body) and ID_RE.match(body["command_id"]):
            t = now()
            db.execute("INSERT OR IGNORE INTO nav_commands (command_id, waypoint_id, map_revision, created_at, updated_at) "
                       "VALUES (?,?,?,?,?)", (body["command_id"], body["waypoint_id"], body["map_revision"], t, t))
            db.execute("UPDATE nav_commands SET attempts=attempts+1, updated_at=? WHERE command_id=?", (now(), body["command_id"]))
        status, out = await call(getattr(client, 'submit', None), body)
        if isinstance(body, dict) and status != 503:
            record(body.get("command_id"), status, out)
        await nav_refresh()   # PC 미션 실행 잠금을 바로 반영 (거절이면 양쪽 상태 다시 조회)
        return reply(status, out)

    @app.get("/api/nav/commands/{command_id}")
    async def nav_get(command_id: str):
        status, out = await call(getattr(client, 'get', None), command_id)
        if status != 503:
            record(command_id, status, out)
        return reply(status, out)

    @app.post("/api/nav/commands/{command_id}/cancel")
    async def nav_cancel(command_id: str):
        status, out = await call(getattr(client, 'cancel', None), command_id)
        if status == 200:
            record(command_id, status, out)   # 취소 거절은 원래 이동 영수증을 바꾸지 않는다
        await nav_refresh()
        return reply(status, out)

    @app.get("/api/nav/history")
    def nav_history(limit: int = 30):
        return db.all("SELECT * FROM nav_commands ORDER BY created_at DESC LIMIT ?", (max(1, min(limit, 500)),))

    # ------------------------------------------------------------ MOCK 진행자 조작 (A·D 사건 흉내, 실제 A에는 없음)
    if isinstance(client, MockNavigationA):
        @app.post("/api/nav/mock/{action}")
        async def nav_mock(action: str, request: Request):
            try:
                b = await request.json()
            except Exception:
                b = {}
            b = b if isinstance(b, dict) else {}
            a = client
            if action == "ready":
                a.fixture_ready(b.get("ok", True))
            elif action == "dispatch":
                return {"applied": a.fixture_dispatch()}
            elif action == "obstacle":
                return {"applied": a.fixture_obstacle(b.get("on", True))}
            elif action == "result":
                cid = b.get("command_id") or a.active
                row = a.rows.get(cid) or {}
                uid = "0" * 32 if b.get("stale") else row.get("goal_uuid", "")
                return {"applied": a.fixture_result(cid, uid, b.get("outcome", "ARRIVED"), b.get("stop_confirmed", True))}
            elif action == "restart":
                a.fixture_restart()
            elif action == "close_review":
                return {"applied": a.fixture_close_review()}
            elif action == "retire":
                return {"applied": a.fixture_retire(b.get("command_id"))}
            elif action == "pose":
                a.fixture_pose(b.get("known", True))
            elif action == "map":
                a.fixture_map(b.get("revision"))
            elif action == "mode":
                a.mode = b.get("mode", "MOCK")
            elif action == "cancel_enabled":
                a.cancel_enabled = bool(b.get("on", True))
            elif action == "faults":
                a.delay_next = float(b.get("delay", 0) or 0)
                a.drop_next = bool(b.get("drop"))
                if "unavailable" in b:
                    a.unavailable = bool(b["unavailable"])
            elif action == "examples":
                return examples_v1()
            elif action == "reset":
                a.reset()
            elif action != "state":
                return reply(404, {"error": "not_found", "reason": "unknown_action"})
            return a.state()
