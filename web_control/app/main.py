"""SMART-LOGISTICS 웹 관제 서버 (E).

실행:  uvicorn app.main:app --host 0.0.0.0 --port 8000      (web_control/ 에서)
환경변수:
  RUN_MODE        MOCK (기본) — A 테스트 대역 사용
                  SIM — A HTTP/JSON 게이트웨이 사용 (WEB_SIM.md, 공항 다중 주문 SIM)
  A_GATEWAY_URL   SIM 에서 A 게이트웨이 주소 (기본 http://127.0.0.1:8765, A와 같은 PC 또는 SSH 터널)
  A_TIMEOUT       SIM 에서 A 응답 대기 초 (기본 3)
  WAYPOINTS_FILE  지점 파일 (.json 또는 .yaml). 기본: MOCK config/waypoints.json, SIM ../experiments/airport_sim/assets/waypoints.yaml (A·C·D 공용 원본)
  MAP_FILE        화면 배경 지도 (Nav2 map yaml + pgm). 기본: SIM ../experiments/airport_sim/assets/airport.yaml (원본), MOCK 없음 ("" 이면 끔)
  DB_PATH         SQLite 경로 (기본 web_control/data/web_control.db)
  MOCK_SPEED      MOCK 로봇 이동 배속 (기본 4)
  MOCK_BAG_SLOTS  MOCK 가상 적재함 2칸 (기본 1 = 켬, 0 = 센서 미사용·수동 인계)
  START_WAYPOINT  MOCK register_jobs 의 start_waypoint_id (기본 HOME). SIM 에서는 A가 정한다
  COST_REVISION   MOCK register_jobs 의 cost_revision (기본 mock-table). SIM 에서는 A가 정한다
"""
import asyncio
import csv
import io
import json
import logging
import math
import os
import sqlite3
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from .db import Database
from .mission_client import MissionClient, MissionConflict, MissionInputError, MissionRecoveryPending, MissionTimeout
from .navigation import register_navigation
from .requests_service import JobOrigin, RequestRejected, RequestService
from .timeline import Timeline

KEEPALIVE_SEC = 2.0   # 바뀐 것이 없어도 이 간격으로 상태를 다시 보낸다 (화면의 연결 끊김 감지용)
BASE_DIR = Path(__file__).resolve().parent.parent
# 공항 SIM 지점·지도는 저장소의 원본(main, PR #24)을 그대로 쓴다 — 사본을 두지 않아 어긋날 일이 없다
AIRPORT_ASSETS = BASE_DIR.parent / "experiments" / "airport_sim" / "assets"
DEFAULT_WAYPOINTS = {"MOCK": BASE_DIR / "config" / "waypoints.json",
                     "SIM": AIRPORT_ASSETS / "waypoints.yaml"}
_ROLE = {"HOME": "출발·대기·최종 복귀", "S": "수거 거점", "G": "탑승구 (전달)"}


def waypoint_config(path: str | Path | None = None) -> dict:
    """지점 파일을 읽어 {waypoints, source, pickups, dropoffs} 로 돌려준다.
    .json: E 기존 형식 (MOCK). .yaml: A·C·D 공용 형식 {frame_id, waypoints: {ID: {x, y, yaw}}} (공항 SIM).
    공항 지점은 S*를 수거, G*를 전달 후보로 둔다 (기획안: 수거 거점 → 탑승구)."""
    path = Path(path or DEFAULT_WAYPOINTS["MOCK"])
    text = path.read_text(encoding="utf-8")
    if path.suffix in (".yaml", ".yml"):
        import yaml
        raw = yaml.safe_load(text)["waypoints"]
        wps = [{"id": k, "x": float(v["x"]), "y": float(v["y"]), "yaw": float(v.get("yaw", 0.0)),
                "role": _ROLE.get(k, _ROLE.get(k[:1], ""))} for k, v in raw.items()]
        pickups = [w["id"] for w in wps if w["id"].startswith("S")]
        dropoffs = [w["id"] for w in wps if w["id"].startswith("G")]
        source = f"{path.name} (A·C·D 공용 지점 파일 형식)"
    else:
        data = json.loads(text)
        wps, source = data["waypoints"], data.get("source", "")
        pickups = dropoffs = [w["id"] for w in wps]
    return {"waypoints": wps, "source": source, "pickups": pickups or [w["id"] for w in wps],
            "dropoffs": dropoffs or [w["id"] for w in wps]}


DEFAULT_MAPS = {"SIM": AIRPORT_ASSETS / "airport.yaml"}


def map_config(path: str | Path | None) -> dict | None:
    """Nav2 지도 yaml(+pgm)을 화면 배경용으로 읽는다. 지도는 표시만 하고 E가 경로·좌표를 계산하지 않는다."""
    if not path:
        return None
    import yaml
    path = Path(path)
    meta = yaml.safe_load(path.read_text(encoding="utf-8"))
    image = (path.parent / meta["image"]).resolve()
    if not image.is_file():
        raise FileNotFoundError(f"지도 이미지가 없습니다: {image}")
    return {"image": image, "resolution": float(meta["resolution"]),
            "origin": [float(v) for v in meta["origin"][:2]], "negate": int(meta.get("negate", 0)),
            "occupied_thresh": float(meta.get("occupied_thresh", 0.65)), "free_thresh": float(meta.get("free_thresh", 0.25)),
            "source": path.name}


def load_waypoints(path: str | Path | None = None) -> dict:
    return {w["id"]: w for w in waypoint_config(path)["waypoints"]}


class JobIn(BaseModel):
    intent_id: str | None = Field(default=None, pattern=r"^[0-9a-f]{32}$")
    pickup: str
    dropoff: str
    origin: JobOrigin | None = None  # 화면 표시용 자기신고 값. 인증·권한 판단에 사용하지 않는다.


class HandoffIn(BaseModel):
    # A는 빈 식별자를 입력 오류로 처리한다 → E가 먼저 막는다 (422)
    mission_id: str = Field(min_length=1, pattern=r"\S")
    step_id: str = Field(min_length=1, pattern=r"\S")


class MissionRunIn(BaseModel):
    mission_id: str = Field(min_length=1, pattern=r"\S")


class ReleaseIn(MissionRunIn):
    model_config = {"extra": "forbid"}
    hold_id: str = Field(min_length=1, pattern=r"\S")


class BagResumeIn(MissionRunIn):
    model_config = {"extra": "forbid"}
    attempt_id: str = Field(min_length=1, pattern=r"\S")


class FaultIn(BaseModel):
    drop_next_ack: bool = False
    not_ready: bool = False
    timeout_next: bool = False


class RecoveryIn(BaseModel):
    required: bool


class SensorIn(BaseModel):
    """MOCK 가상 적재함 조작. slot·value 를 주면 그 칸 센서 값을 바꾼다 (value None = 미확인)."""
    slot: int | None = Field(default=None, ge=1, le=2)
    value: bool | None = None
    auto: bool | None = None       # 도착 후 직원이 넣은/꺼낸 것처럼 자동 변경
    enabled: bool | None = None    # False = 센서 미연동 (bag_slots 없음)


def create_app(db_path: str | Path | None = None, client: MissionClient | None = None,
               run_mode: str | None = None, auto_sync: bool | None = None,
               waypoints_file: str | Path | None = None, map_file: str | Path | None = None,
               nav_mode: str | None = None, nav_client=None) -> FastAPI:
    """테스트에서 임시 DB·A 대역을 넣어 만들 수 있도록 팩토리로 둔다."""
    run_mode = (run_mode or os.getenv("RUN_MODE", "MOCK")).upper()
    if run_mode not in DEFAULT_WAYPOINTS:
        raise RuntimeError(f"RUN_MODE={run_mode} 는 아직 없습니다 (MOCK 또는 SIM)")
    wp_conf = waypoint_config(waypoints_file or os.getenv("WAYPOINTS_FILE") or DEFAULT_WAYPOINTS[run_mode])
    waypoints = {w["id"]: w for w in wp_conf["waypoints"]}
    waypoint_source = wp_conf["source"]
    map_path = map_file if map_file is not None else os.getenv("MAP_FILE", DEFAULT_MAPS.get(run_mode, ""))
    map_conf = map_config(map_path)
    db_path = db_path or os.getenv("DB_PATH", BASE_DIR / "data" / "web_control.db")
    if client is None:
        if run_mode == "SIM":
            from .http_mission import DEFAULT_URL, HttpMissionClient
            client = HttpMissionClient(os.getenv("A_GATEWAY_URL", DEFAULT_URL), timeout=float(os.getenv("A_TIMEOUT", "3")))
        else:
            from .mock_mission import MockMissionManager
            client = MockMissionManager(waypoints, speed_scale=float(os.getenv("MOCK_SPEED", "4")),
                                        bag_sensors=os.getenv("MOCK_BAG_SLOTS", "1") != "0")
            client.auto_dispatch = client.bag_sensors
            client.requires_mission_id = client.auto_dispatch
            delay = os.getenv("MOCK_NEXT_MISSION_AFTER_SEC")
            if delay is not None:
                try:
                    seconds = float(delay)
                    if not math.isfinite(seconds) or seconds <= 0:
                        raise ValueError
                except ValueError as exc:
                    raise ValueError("MOCK_NEXT_MISSION_AFTER_SEC는 유한한 양수여야 합니다") from exc
                client.next_mission_after = seconds

    if auto_sync is None:
        auto_sync = os.getenv("AUTO_SYNC", "1") != "0"
    clients: set[WebSocket] = set()
    send_lock = asyncio.Lock()
    next_read = published_read = 0
    last_frame = None
    last_sent = 0.0   # 마지막으로 모든 화면에 보낸 시각 (KEEPALIVE_SEC 재전송 기준)

    async def snapshot() -> tuple[int, dict]:
        nonlocal next_read
        # HTTP와 WebSocket 모두 A를 읽기 시작한 순서로 비교한다.
        next_read += 1
        read = next_read
        try:
            a_state = await client.snapshot()
            a_ok = True
        except Exception as e:  # A 상태를 못 받으면 화면에 '연결 끊김'을 표시 (E가 상태를 추측하지 않음)
            a_state, a_ok = {"error": f"{type(e).__name__}: {e}"}, False
        if read >= getattr(app.state, "last_a_read", 0):   # 무적재 화면의 적재함 잠금용 (늦게 끝난 조회로 덮어쓰지 않음)
            app.state.last_a_read, app.state.last_a = read, (a_ok, a_state)
        return read, {
            "run_mode": run_mode,
            "a_connected": a_ok,
            "a_state": a_state,
            "job_requests": svc.list_job_requests(50),
            "handoffs": svc.list_handoffs(50),
            "events": timeline.recent(40),   # 경고·정지·복구·도착 기록 (E가 A 상태 변화를 본 시점)
            "nav": getattr(app.state, "nav_summary", None),   # 무적재 이동 요약 (PC 미션 실행 잠금용, A 판정 아님)
        }

    async def broadcast(*, joining: WebSocket | None = None, changes_only=False):
        nonlocal published_read, last_frame, last_sent
        read, snap = await snapshot()
        async with send_lock:
            # If a newer read has already been published, a late reader (including
            # a new dashboard) must use the published frame, not its stale copy.
            notify_all = False
            if read > published_read:
                # 바뀌었을 때 + 바뀐 것이 없어도 KEEPALIVE_SEC 마다 다시 보낸다 — 화면은 일정 시간 소식이 없으면 연결 끊김으로 본다
                notify_all = (not changes_only or snap != last_frame
                              or time.monotonic() - last_sent >= KEEPALIVE_SEC)
                published_read, last_frame = read, snap
                if notify_all:
                    last_sent = time.monotonic()
            else:
                snap = None
            if joining is not None:
                clients.add(joining)
            recipients = list(clients) if notify_all else []
            if not notify_all and joining is not None:
                recipients.append(joining)
            if recipients:
                text = json.dumps({"read_id": published_read, **last_frame}, ensure_ascii=False, default=str)
            for ws in recipients:
                try:
                    await ws.send_text(text)
                except Exception:
                    clients.discard(ws)
        return snap

    start_waypoint = os.getenv("START_WAYPOINT", "HOME")
    cost_revision = os.getenv("COST_REVISION", "mock-table")
    db = Database(db_path)
    timeline = Timeline(db)
    svc = RequestService(db, client, on_change=broadcast,
                         start_waypoint_id=start_waypoint, cost_revision=cost_revision)

    async def poll_a():
        """A 상태가 바뀌면 방송 (전송 방식 확정 전 MOCK에서는 폴링)."""
        nav_at = 0.0
        while True:
            if time.monotonic() - nav_at >= 1.0:   # 무적재 요약은 1초마다 (A 부하를 줄임)
                nav_at = time.monotonic()
                try:
                    await app.state.nav_refresh()
                except Exception:
                    logging.getLogger(__name__).exception("무적재 상태 조회 실패, 다음 주기에 재시도")
            try:
                snap = await broadcast(changes_only=True)
                if auto_sync and snap and snap["a_connected"]:
                    try:
                        await svc.sync_with_a(snap["a_state"])
                    except Exception:
                        pass   # 동기화 실패는 다음 주기에 다시 시도 (기록은 열린 상태 그대로)
                # 운행 기록: A 상태가 바뀐 순간을 남기고, 새 기록이 생겼으면 바로 다시 보낸다
                if snap and timeline.observe(snap):
                    await broadcast(changes_only=True)
            except sqlite3.Error:
                logging.getLogger(__name__).exception("관제 기록 저장소 오류, 다음 조회에서 재시도")
            await asyncio.sleep(0.2)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        if hasattr(client, "start"):
            await client.start()
        app.state.recovered = await svc.recover()   # 재시작 시 결과 미확인 요청 재전송
        poller = asyncio.create_task(poll_a())
        yield
        poller.cancel()
        if hasattr(client, "stop"):
            await client.stop()
        if hasattr(getattr(app.state, "nav", None), "stop"):
            await app.state.nav.stop()
        db.close()

    app = FastAPI(title="SMART-LOGISTICS Web Control (E)", lifespan=lifespan)
    app.state.svc, app.state.client, app.state.db = svc, client, db

    @app.middleware("http")
    async def no_stale_pages(request, call_next):
        """화면 파일(HTML·JS·CSS)은 매번 서버에 확인하게 한다 — 수정 후에도 휴대폰·PC가 옛 화면을 쓰지 않도록.
        no-cache 는 저장은 하되 쓰기 전에 ETag 로 재확인하므로, 바뀌지 않았으면 304 로 끝난다."""
        response = await call_next(request)
        if not request.url.path.startswith("/api/"):
            response.headers["Cache-Control"] = "no-cache"
        return response

    # ------------------------------------------------------------ 조회
    @app.get("/api/config")
    def get_config():
        a_decides = run_mode != "MOCK"   # SIM: 시작 지점·비용표 버전은 A가 정한다 (a_state.cost_revision 표시)
        return {"run_mode": run_mode, "waypoints": list(waypoints.values()),
                "pickups": wp_conf["pickups"], "dropoffs": wp_conf["dropoffs"],
                "waypoint_source": waypoint_source,
                "start_waypoint": None if a_decides else start_waypoint,
                "cost_revision": None if a_decides else cost_revision,
                "map": None if map_conf is None else {
                    "image_url": "/api/map/image", "resolution": map_conf["resolution"], "origin": map_conf["origin"],
                    "negate": map_conf["negate"], "occupied_thresh": map_conf["occupied_thresh"],
                    "free_thresh": map_conf["free_thresh"], "source": map_conf["source"]}}

    @app.get("/api/map/image")
    def get_map_image():
        """Nav2 점유 격자 원본(PGM)을 그대로 준다. 화면(app.js)이 읽어 배경으로 그린다."""
        if map_conf is None:
            raise HTTPException(404, "지도가 설정되지 않았습니다")
        return FileResponse(map_conf["image"], media_type="image/x-portable-graymap")

    @app.get("/api/state")
    async def get_state():
        read, snap = await snapshot()
        return {"read_id": read, **snap}

    @app.get("/api/events")
    def get_events(limit: int = 200):
        return timeline.recent(max(1, min(limit, 2000)))

    @app.get("/api/events.csv")
    def get_events_csv():
        """운행 기록 내려받기: 상태 변화 + 주문 접수 + 인계 요청을 시간순으로 한 표에."""
        rows = [(e["t"], "상태", e["mission_id"] or "", e["level"], e["text"], e["detail"] or "") for e in timeline.every()]
        rows += [(r["updated_at"], "주문", r["mission_id"] or "", r["status"], f"{r['pickup']} → {r['dropoff']} {r['job_id'] or ''}".strip(),
                  r["last_error"] or r["reason"] or "") for r in svc.list_job_requests(100000)]
        rows += [(h["updated_at"], "인계", h["mission_id"], h["status"], h["step_id"],
                  "; ".join(filter(None, [f"{h['attempts']}회 전송" if h["attempts"] > 1 else "", h["last_error"] or ""])))
                 for h in svc.list_handoffs(100000)]
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["시각(UTC)", "구분", "미션", "상태", "내용", "오류·사유"])

        # Keep identifiers and free text literal when opening the export in a spreadsheet.
        def cell(value):
            return "'" + value if value.lstrip().startswith(("=", "+", "-", "@")) else value

        for row in sorted(rows, key=lambda r: r[0]):
            w.writerow(map(cell, row))
        return Response("\ufeff" + buf.getvalue(), media_type="text/csv; charset=utf-8",
                        headers={"Content-Disposition": 'attachment; filename="moveit_log.csv"'})

    @app.get("/api/recovery")
    def get_recovery():
        return getattr(app.state, "recovered", None)

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        try:
            await broadcast(joining=ws, changes_only=True)
            while True:
                await ws.receive_text()
        except WebSocketDisconnect:
            pass
        finally:
            clients.discard(ws)

    # ------------------------------------------------------------ Job 요청 (E → A)
    @app.post("/api/job-requests", status_code=201)
    async def create_job_request(body: JobIn):
        if body.pickup not in wp_conf["pickups"] or body.dropoff not in wp_conf["dropoffs"]:
            raise HTTPException(422, f"선택할 수 없는 지점입니다 (수거: {', '.join(wp_conf['pickups'])} / "
                                     f"전달: {', '.join(wp_conf['dropoffs'])})")
        if body.pickup == body.dropoff:
            raise HTTPException(422, "수거 지점과 전달 지점이 같습니다")
        try:
            return await svc.request_job(body.pickup, body.dropoff, intent_id=body.intent_id, origin=body.origin)
        except RequestRejected as e:
            raise HTTPException(409, str(e)) from e

    @app.post("/api/job-requests/{request_id}/retry")
    async def retry_job_request(request_id: str):
        try:
            return await svc.retry_job(request_id)
        except KeyError:
            raise HTTPException(404, "요청 기록이 없습니다")

    @app.get("/api/job-requests")
    def list_job_requests():
        return svc.list_job_requests()

    # ------------------------------------------------------------ 인계 요청 (E → A)
    @app.post("/api/mission/run")
    async def request_mission_run(body: MissionRunIn):
        """미션 실행 요청 (INTERFACES §11.1). 허용 여부는 A가 결정한다. 결과를 모르면 504 → 같은 요청을 다시 보내면 된다."""
        try:
            result = await client.request_mission_run(body.mission_id)
        except MissionInputError as e:
            raise HTTPException(422, f"A 입력 오류: {e}")
        except MissionConflict as e:
            raise HTTPException(409, f"A 충돌: {e}")
        except MissionRecoveryPending as e:
            raise HTTPException(503, f"A 복구 확인 중: {e}")
        except MissionTimeout as e:
            raise HTTPException(504, f"결과 미확인 — 다시 요청하세요 ({e})")
        try:   # 거절·수락 직후 무적재 쪽도 다시 조회 (양쪽 상태 갱신, 자동 재실행 없음)
            await app.state.nav_refresh()
        except Exception:
            pass
        await broadcast()
        return {"mission_id": body.mission_id, **result}

    async def control(action, **fields):
        operation = getattr(client, action, None)
        if operation is None:
            raise HTTPException(409, "관제 제어가 연결되지 않았습니다")
        try:
            result = await operation(**fields)
        except (MissionInputError, MissionConflict, MissionRecoveryPending) as e:
            raise HTTPException(409, str(e))
        except MissionTimeout:
            raise HTTPException(504, "제어 결과 미확인. 현재 상태를 다시 확인하세요.")
        await broadcast()
        return result

    @app.post("/api/mission/hold")
    async def hold(body: MissionRunIn):
        return await control("hold", mission_id=body.mission_id)

    @app.post("/api/mission/release")
    async def release(body: ReleaseIn):
        return await control("release", mission_id=body.mission_id, hold_id=body.hold_id)

    @app.post("/api/mission/resume")
    async def resume_bag(body: BagResumeIn):
        if run_mode != "SIM" or not hasattr(client, "resume_bag"):
            raise HTTPException(409, "재출발 연동이 없습니다")
        try:
            result = await client.resume_bag(body.mission_id, body.attempt_id)
        except MissionInputError as e:
            raise HTTPException(422, str(e))
        except (MissionConflict, MissionRecoveryPending) as e:
            raise HTTPException(409, str(e))
        except MissionTimeout:
            raise HTTPException(504, "재출발 결과 미확인 — 상태를 다시 조회하세요")
        await broadcast()
        return result

    @app.post("/api/handoffs", status_code=201)
    async def create_handoff(body: HandoffIn):
        try:
            return await svc.request_handoff(body.mission_id, body.step_id)
        except RequestRejected as e:
            raise HTTPException(409, str(e))

    @app.post("/api/handoffs/{event_id}/retry")
    async def retry_handoff(event_id: str):
        try:
            return await svc.retry_handoff(event_id)
        except KeyError:
            raise HTTPException(404, "인계 기록이 없습니다")

    @app.get("/api/handoffs")
    def list_handoffs():
        return svc.list_handoffs()

    # ------------------------------------------------------------ MOCK 결함 주입 (시연·테스트용)
    if run_mode == "MOCK":
        @app.post("/api/mock/faults")
        async def set_faults(body: FaultIn):
            if not hasattr(client, "drop_next_ack"):
                raise HTTPException(400, "결함 주입을 지원하지 않는 대역입니다")
            client.drop_next_ack, client.timeout_next = body.drop_next_ack, body.timeout_next
            client.ready = not body.not_ready
            return body

        @app.post("/api/mock/recovery")
        async def set_recovery(body: RecoveryIn):
            """A 재시작 후 복구 확인 중 상태를 켜고 끈다 (RecoveryPending 시연)."""
            if not hasattr(client, "recovery_required"):
                raise HTTPException(400, "복구 상태를 지원하지 않는 대역입니다")
            client.recovery_required = body.required
            await broadcast()
            return body

        @app.post("/api/mock/sensors")
        async def set_sensors(body: SensorIn):
            """가상 적재함 센서 (실물 적외선 센서 도착 전 시연용, MOCK 전용)."""
            if not hasattr(client, "set_sensor"):
                # A 결합 MOCK(HTTP): A 쪽 시험 도구가 /v1/mock/sensors 를 열어 둔 경우에만 그대로 넘긴다 (실제 A 에는 없음)
                http = getattr(client, "_http", None)
                if http is None or body.enabled is not None:
                    raise HTTPException(400, "가상 센서를 지원하지 않는 대역입니다")
                try:
                    r = await http.post("/v1/mock/sensors", json=body.model_dump(exclude_none=False, exclude={"enabled"}))
                except Exception:
                    raise HTTPException(503, "A 응답 없음")
                if r.status_code != 200:
                    if body.slot is None and body.auto is None:   # 상태만 물음: 조작 없는 A MOCK (센서는 A 가 도착 뒤 자동 변경)
                        return {"enabled": True, "auto": None}
                    raise HTTPException(400, "A MOCK 에 가상 센서 조작이 없습니다 (combined_mock_sensors.py 로 띄우세요)")
                await broadcast()
                return {"enabled": True, **r.json()}
            if body.enabled is False and getattr(client, "auto_dispatch", False):
                raise HTTPException(409, "자동 운행 중에는 적재함 감지를 유지합니다")
            if body.enabled is not None:
                client.bag_sensors = body.enabled
            if body.auto is not None:
                client.sensor_auto = body.auto
            if body.slot is not None:
                client.set_sensor(body.slot, body.value)
            await broadcast()
            return {"enabled": client.bag_sensors, "auto": client.sensor_auto, "occupied": client.occupied}

    # 강의실 무적재 이동 (docs/REAL_NAVIGATION_API.md v1). 지금은 A의 로컬 MOCK 만 연결 — 기존 물류 경로와 별개
    if run_mode != "MOCK":
        # Do not let a SIM client or inherited NAV_* settings enable the MOCK controls.
        nav_mode, nav_client = "OFF", None
    register_navigation(app, db, BASE_DIR / "static", nav_mode=nav_mode, client=nav_client,
                        logistics_url=getattr(client, "base_url", None),
                        logistics_busy=lambda: bool(getattr(client, "run_authorized", False) or getattr(client, "hold_id", None))
                        and getattr(client, "mission_status", "idle") in ("active", "returning_home"))

    if run_mode == "MOCK" and getattr(client, "auto_dispatch", False):
        # 같은 이벤트 루프 안에서 무적재 이동의 현재 점유와 미확인 명령을 함께 본다.
        from .navigation_mock import MockNavigationA

        def available():
            nav = app.state.nav
            return nav is None or (isinstance(nav, MockNavigationA) and not nav.active
                                   and not nav.unavailable and not app.state.nav_summary.get("lock"))
        client.can_dispatch = available

    if run_mode == "MOCK":
        @app.get("/sensors", include_in_schema=False)
        async def sensors_page():
            """MOCK 전용 적재함 센서 흉내 페이지 (가방 넣기/꺼내기). 실제 센서·실차에는 없다."""
            return FileResponse(BASE_DIR / "static" / "sensors.html")

    if run_mode in ("MOCK", "SIM"):
        @app.get("/kiosk", include_in_schema=False)
        async def kiosk_page():
            """직원용 운반 등록·조회 시연 화면. 정적 경로로 직접 열리지 않도록 분리한다."""
            return FileResponse(BASE_DIR / "pages" / "kiosk.html")

    @app.get("/handoff", include_in_schema=False)
    async def handoff_page():
        """현장 인계 화면 (로봇에 붙인 휴대폰, 가로). 같은 서버·같은 API를 쓴다."""
        return FileResponse(BASE_DIR / "static" / "handoff.html")

    app.mount("/", StaticFiles(directory=BASE_DIR / "static", html=True), name="static")
    return app


app = create_app() if os.getenv("WEB_CONTROL_NO_APP") is None else None
