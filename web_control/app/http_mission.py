"""A HTTP/JSON 게이트웨이 어댑터 (SIM).

계약: ros2_ws/src/mission_manager/WEB_SIM.md (PR #25 "A↔E 연결 계약")
A 게이트웨이: ros2_ws/src/mission_manager/mission_manager/web_gateway.py (기본 http://127.0.0.1:8765)

E 동작           요청
  화면 갱신       GET  /v1/state
  주문 등록       POST /v1/jobs      {"mission_id", "job_id", "pickup", "dropoff"}
  미션 실행       POST /v1/run       {"mission_id"}
  재적재 후 출발  POST /v1/resume    {"mission_id", "attempt_id"} (자동 재전송 금지)
  적재·하역 확인  POST /v1/handoffs  {"mission_id", "step_id", "event_id"}

응답 → E 처리
  200                         A의 결과 (outcome)
  409 error=conflict          MissionConflict    (다른 미션 ID, 등록된 주문과 다른 내용)
  409 error=recovery_pending  MissionRecoveryPending (복구 끝난 뒤 같은 요청 재전송)
  422 / 415 / 그 밖의 4xx      MissionInputError
  503(error=unconfirmed)·5xx·시간 초과·연결 끊김  MissionTimeout (결과 미확인 → 주문·인계만 같은 요청 재전송)

"중복" 같은 문구만 보고 접수 성공으로 처리하지 않는다. 같은 주문·인계를 다시 보내면 A가 같은 응답을 준다.
게이트웨이는 127.0.0.1에서만 받으므로 E 서버를 A와 같은 PC에서 띄우거나 SSH 터널을 쓴다.
"""
import httpx

from .mission_client import (
    DROPOFF, PICKUP, MissionConflict, MissionInputError, MissionRecoveryPending, MissionTimeout,
)

DEFAULT_URL = "http://127.0.0.1:8765"


class HttpMissionClient:
    """MissionClient 의 SIM 구현. 상태는 A가 소유하고, 이 클래스는 요청·응답만 옮긴다."""

    requires_mission_id = True          # 주문 등록 전에 A 상태에서 mission_id를 읽어 저장해야 함
    duplicate_means_registered = False  # 'duplicate' 문구를 접수 성공으로 보지 않는다 (계약)
    idempotent_resend = True            # 같은 주문·인계 재전송에 A가 같은 응답 → 결과 미확인은 자동 재전송해도 안전

    def __init__(self, base_url: str = DEFAULT_URL, timeout: float = 3.0, transport: httpx.AsyncBaseTransport | None = None):
        self.base_url = base_url.rstrip("/")
        self._http = httpx.AsyncClient(base_url=self.base_url, timeout=timeout, transport=transport)

    async def stop(self):
        await self._http.aclose()

    # ------------------------------------------------------------------ 전송
    async def _request(self, method: str, path: str, body: dict | None = None) -> dict:
        try:
            r = await self._http.request(method, path, json=body)
        except httpx.TimeoutException as e:
            raise MissionTimeout(f"A 응답 시간 초과 ({method} {path})") from e
        except httpx.TransportError as e:
            raise MissionTimeout(f"A 연결 실패 ({type(e).__name__}: {e})") from e
        try:
            data = r.json()
        except ValueError:
            data = None
        if r.status_code == 200:
            if not isinstance(data, dict):
                raise MissionTimeout(f"A 응답 본문 미확인 ({method} {path})")
            return data
        if not isinstance(data, dict):
            data = {}
        reason = str(data.get("reason") or data.get("error") or r.text or r.status_code)
        if r.status_code == 409 and data.get("error") == "recovery_pending":
            raise MissionRecoveryPending(reason)
        if r.status_code == 409:
            if data.get("error") == "conflict":
                raise MissionConflict(reason)
            raise MissionTimeout(f"A 충돌 응답 사유 미확인: {reason}")
        if r.status_code >= 500:
            raise MissionTimeout(f"A 결과 미확인 (HTTP {r.status_code} {data.get('error', '')}): {reason}".strip())
        raise MissionInputError(f"HTTP {r.status_code}: {reason}")

    # ------------------------------------------------------------------ MissionClient
    async def snapshot(self) -> dict:
        state = await self._request("GET", "/v1/state")
        if not isinstance(state.get("mission_id"), str) or not state["mission_id"].strip():
            raise MissionTimeout("A 상태 응답의 mission_id 미확인")
        return state

    async def register_jobs(self, steps, start_waypoint_id, cost_revision, mission_id=None) -> int:
        """E의 TaskStep 쌍을 게이트웨이 주문 1건으로 바꿔 보낸다. 시작 지점·비용표 버전은 A가 정한다."""
        if not mission_id:
            raise MissionInputError("mission_id가 없습니다 (A 상태를 먼저 읽어야 함)")
        kinds = {s["kind"]: s for s in steps}
        if set(kinds) != {PICKUP, DROPOFF} or len(steps) != 2 or len({s["job_id"] for s in steps}) != 1:
            raise MissionInputError("SIM 게이트웨이는 주문 1건(수거 1·전달 1)만 받습니다")
        body = {"mission_id": mission_id, "job_id": steps[0]["job_id"],
                "pickup": kinds[PICKUP]["waypoint_id"], "dropoff": kinds[DROPOFF]["waypoint_id"]}
        res = await self._request("POST", "/v1/jobs", body)
        if (res.get("outcome") != "accepted" or res.get("mission_id") != mission_id
                or res.get("job_id") != body["job_id"]):
            raise MissionTimeout("현재 미션과 주문에 대한 A 접수 결과 미확인")
        return 0

    async def request_mission_run(self, mission_id: str) -> dict:
        res = await self._request("POST", "/v1/run", {"mission_id": mission_id})
        if res.get("outcome") not in ("accepted", "rejected"):
            raise MissionTimeout("A 실행 승인 결과 미확인")
        return {"outcome": res["outcome"], "reason": res.get("reason", "")}

    async def hold(self, mission_id):
        result = await self._request("POST", "/v1/hold", {"mission_id": mission_id})
        if result.get("outcome") != "accepted" or not result.get("hold_id"):
            raise MissionTimeout("관제 정지 접수 미확인")
        return result

    async def release(self, mission_id, hold_id):
        result = await self._request("POST", "/v1/release", {"mission_id": mission_id, "hold_id": hold_id})
        if result.get("outcome") != "accepted":
            raise MissionTimeout("관제 정지 해제 미확인")
        return result

    async def resume_bag(self, mission_id: str, attempt_id: str) -> dict:
        res = await self._request("POST", "/v1/resume",
                                  {"mission_id": mission_id, "attempt_id": attempt_id})
        replacement = res.get("attempt_id")
        if (res.get("outcome") != "accepted" or not isinstance(replacement, str)
                or not replacement.strip() or replacement.strip() == attempt_id.strip()):
            raise MissionTimeout("A 재출발 승인 결과 미확인")
        return {"outcome": "accepted", "attempt_id": replacement}

    async def handoff(self, event_id: str, mission_id: str, step_id: str) -> str:
        res = await self._request("POST", "/v1/handoffs",
                                  {"mission_id": mission_id, "step_id": step_id, "event_id": event_id})
        outcome = res.get("outcome")
        if outcome not in ("accepted", "rejected", "conflict"):
            raise MissionTimeout("A 인계 결과 미확인")
        return outcome
