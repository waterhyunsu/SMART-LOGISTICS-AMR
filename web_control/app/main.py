"""SMART-LOGISTICS 웹 관제 서버 (E).

실행:  uvicorn app.main:app --host 0.0.0.0 --port 8000      (web_control/ 에서)
환경변수:
  RUN_MODE        MOCK (기본) — A 테스트 대역 사용
                  SIM — A HTTP/JSON 게이트웨이 사용 (PR #25 WEB_SIM.md, 공항 단일 주문 SIM)
  A_GATEWAY_URL   SIM 에서 A 게이트웨이 주소 (기본 http://127.0.0.1:8765, A와 같은 PC 또는 SSH 터널)
  A_TIMEOUT       SIM 에서 A 응답 대기 초 (기본 3)
  WAYPOINTS_FILE  지점 파일 (.json 또는 .yaml). 기본: MOCK config/waypoints.json, SIM ../experiments/airport_sim/assets/waypoints.yaml (A·C·D 공용 원본)
  MAP_FILE        화면 배경 지도 (Nav2 map yaml + pgm). 기본: SIM ../experiments/airport_sim/assets/airport.yaml (원본), MOCK 없음 ("" 이면 끔)
  DB_PATH         SQLite 경로 (기본 web_control/data/web_control.db)
  MOCK_SPEED      MOCK 로봇 이동 배속 (기본 4)
  START_WAYPOINT  MOCK register_jobs 의 start_waypoint_id (기본 HOME). SIM 에서는 A가 정한다
  COST_REVISION   MOCK register_jobs 의 cost_revision (기본 mock-table). SIM 에서는 A가 정한다
"""
import asyncio
import json
import os
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from .db import Database
from .mission_client import MissionClient, MissionConflict, MissionInputError, MissionRecoveryPending, MissionTimeout
from .requests_service import RequestRejected, RequestService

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


class HandoffIn(BaseModel):
    # A는 빈 식별자를 입력 오류로 처리한다 → E가 먼저 막는다 (422)
    mission_id: str = Field(min_length=1, pattern=r"\S")
    step_id: str = Field(min_length=1, pattern=r"\S")


class MissionRunIn(BaseModel):
    mission_id: str = Field(min_length=1, pattern=r"\S")


class BagResumeIn(MissionRunIn):
    model_config = {"extra": "forbid"}
    attempt_id: str = Field(min_length=1, pattern=r"\S")


class FaultIn(BaseModel):
    drop_next_ack: bool = False
    not_ready: bool = False
    timeout_next: bool = False


class RecoveryIn(BaseModel):
    required: bool


def create_app(db_path: str | Path | None = None, client: MissionClient | None = None,
               run_mode: str | None = None, auto_sync: bool | None = None,
               waypoints_file: str | Path | None = None, map_file: str | Path | None = None) -> FastAPI:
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
            client = MockMissionManager(waypoints, speed_scale=float(os.getenv("MOCK_SPEED", "4")))

    if auto_sync is None:
        auto_sync = os.getenv("AUTO_SYNC", "1") != "0"
    clients: set[WebSocket] = set()
    send_lock = asyncio.Lock()
    next_read = published_read = 0
    last_frame = None

    async def snapshot() -> dict:
        try:
            a_state = await client.snapshot()
            a_ok = True
        except Exception as e:  # A 상태를 못 받으면 화면에 '연결 끊김'을 표시 (E가 상태를 추측하지 않음)
            a_state, a_ok = {"error": f"{type(e).__name__}: {e}"}, False
        return {
            "run_mode": run_mode,
            "a_connected": a_ok,
            "a_state": a_state,
            "job_requests": svc.list_job_requests(50),
            "handoffs": svc.list_handoffs(50),
        }

    async def broadcast(*, joining: WebSocket | None = None, changes_only=False):
        nonlocal next_read, published_read, last_frame
        next_read += 1
        read = next_read
        snap = await snapshot()
        async with send_lock:
            # If a newer read has already been published, a late reader (including
            # a new dashboard) must use the published frame, not its stale copy.
            notify_all = False
            if read > published_read:
                text = json.dumps(snap, ensure_ascii=False, default=str)
                notify_all = not changes_only or text != last_frame
                published_read, last_frame = read, text
            else:
                snap = None
            if joining is not None:
                clients.add(joining)
            recipients = list(clients) if notify_all else []
            if not notify_all and joining is not None:
                recipients.append(joining)
            for ws in recipients:
                try:
                    await ws.send_text(last_frame)
                except Exception:
                    clients.discard(ws)
        return snap

    start_waypoint = os.getenv("START_WAYPOINT", "HOME")
    cost_revision = os.getenv("COST_REVISION", "mock-table")
    db = Database(db_path)
    svc = RequestService(db, client, on_change=broadcast,
                         start_waypoint_id=start_waypoint, cost_revision=cost_revision)

    async def poll_a():
        """A 상태가 바뀌면 방송 (전송 방식 확정 전 MOCK에서는 폴링)."""
        while True:
            snap = await broadcast(changes_only=True)
            if auto_sync and snap and snap["a_connected"]:
                try:
                    await svc.sync_with_a(snap["a_state"])
                except Exception:
                    pass   # 동기화 실패는 다음 주기에 다시 시도 (기록은 열린 상태 그대로)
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
        db.close()

    app = FastAPI(title="SMART-LOGISTICS Web Control (E)", lifespan=lifespan)
    app.state.svc, app.state.client, app.state.db = svc, client, db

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
        return await snapshot()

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
            return await svc.request_job(body.pickup, body.dropoff, intent_id=body.intent_id)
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
        await broadcast()
        return {"mission_id": body.mission_id, **result}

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

    app.mount("/", StaticFiles(directory=BASE_DIR / "static", html=True), name="static")
    return app


app = create_app() if os.getenv("WEB_CONTROL_NO_APP") is None else None
