"""Job 요청·인계 요청의 발신 기록과 재전송 (E 가이드 1·2).

규칙 (INTERFACES §5.3):
  1. 작업자 조작마다 새 ID 발급 → **먼저 DB에 기록** → A로 전송 → 결과 기록
  2. 응답 미확인(타임아웃)은 실패가 아니다 → UNCONFIRMED 로 두고 **같은 ID로** 재전송
  3. A가 이미 처리한 이벤트를 재전송하면 A는 최초 결과를 돌려준다 → 같은 인계가 두 번 반영되지 않음
  4. 서버 재시작 시 PENDING_SEND / UNCONFIRMED 기록은 기존 ID로 재전송한다
  5. A가 복구 확인 중(RecoveryPending)이면 RECOVERY_PENDING 으로 두고, 복구가 끝난 뒤 같은 ID로 재전송한다
  6. 같은 ID 전송이 겹쳐도 먼저 저장된 최종 결과는 늦게 끝난 전송이 덮어쓰지 않는다
  7. A 상태와 E 기록이 어긋나면(E는 결과 미확인인데 A는 단계·Job을 이미 완료/등록, 또는 A 복구가 끝났는데
     E는 복구 대기) 같은 ID로 다시 보내 A의 결과를 받아와 맞춘다 (E 가이드 2 "A의 결과를 조회해 동기화")

작업 등록은 A `register_jobs(steps, start_waypoint_id, cost_revision)`에 맞춘다.
  - E가 주문마다 고유한 job_id를 만들고, 기록할 때 함께 저장한다 → 재전송해도 같은 job_id·step_id
  - A는 같은 job_id를 다시 받으면 'duplicate job or step'으로 거부한다. 이 job_id는 이 주문 기록에서만
    만들어지므로, 재전송(시도 2회 이상)에서 이 응답이 오면 앞선 전송이 이미 등록된 것으로 보고 ACCEPTED 처리한다.
    (MOCK 한정 해석. SIM 게이트웨이는 같은 주문 재전송에 같은 응답을 주므로 이 해석을 쓰지 않는다.)
  - start_waypoint_id·cost_revision 은 MOCK에서만 서버 설정값으로 넣는다 (START_WAYPOINT, COST_REVISION).

SIM(A HTTP 게이트웨이, WEB_SIM.md)에서는:
  - 처음 보내기 전에 A 상태(/v1/state)에서 mission_id를 읽어 이 기록에 저장하고, 재전송에도 같은 값을 쓴다.
  - 시작 지점·비용표 버전은 A가 정하므로 E가 보내지 않는다.
  - 'duplicate' 같은 문구만 보고 접수 성공으로 처리하지 않는다 (같은 주문 재전송에는 A가 같은 응답을 준다).
  - 409 conflict(다른 미션·다른 주문 내용)는 CONFLICT 로 끝낸다.
"""
import time
import uuid
from typing import Literal

from .db import FINAL_STATUSES, OPEN_STATUSES, Database, now
from .mission_client import (
    MissionClient, MissionConflict, MissionInputError, MissionRecoveryPending, MissionTimeout, job_steps,
)


JobOrigin = Literal["phone", "kiosk", "pc"]
_OPEN_SQL = "(" + ",".join(f"'{x}'" for x in OPEN_STATUSES) + ")"


def _released_mission(state):
    return state.get("mission_id") if state and state.get("recovery_required") is False else None


class RequestRejected(Exception):
    """E 쪽에서 요청을 받지 않음 (API 409)."""


class RequestService:
    def __init__(self, db: Database, client: MissionClient, on_change=None,
                 start_waypoint_id: str = "HOME", cost_revision: str = "mock-table"):
        self.db, self.client = db, client
        self.on_change = on_change  # 기록이 바뀌면 호출 (웹소켓 방송용)
        self.start_waypoint_id, self.cost_revision = start_waypoint_id, cost_revision
        self._sync_tried: dict[str, float] = {}   # 자동 동기화 재전송 간격 제한 (같은 기록을 연달아 보내지 않음)

    async def _changed(self):
        if self.on_change:
            await self.on_change()

    # ------------------------------------------------------------------ Job 요청
    async def request_job(self, pickup: str, dropoff: str, *, intent_id: str | None = None,
                          origin: JobOrigin | None = None) -> dict:
        rid = f"req-{intent_id or uuid.uuid4().hex}"
        jid = f"JOB-{uuid.uuid4().hex.upper()}"
        t = now()
        inserted = self.db.execute(
            "INSERT INTO job_requests(request_id, pickup, dropoff, status, job_id, created_at, updated_at, origin) "
            "VALUES (?,?,?,?,?,?,?,?) ON CONFLICT(request_id) DO NOTHING",
            (rid, pickup, dropoff, "PENDING_SEND", jid, t, t, origin),
        )
        if not inserted:
            row = self.get_job_request(rid)
            if (row["pickup"], row["dropoff"]) != (pickup, dropoff):
                raise RequestRejected("같은 주문 요청 ID에 다른 지점이 지정되었습니다")
            return row
        return await self._send_job(rid)

    async def retry_job(self, request_id: str) -> dict:
        row = self.get_job_request(request_id)
        if row and await self._still_held(row, request_id):
            return self.get_job_request(request_id)
        return await self._send_job(request_id)

    async def _send_job(self, request_id: str) -> dict:
        row = self.get_job_request(request_id)
        if row is None:
            raise KeyError(request_id)
        if row["status"] in FINAL_STATUSES:
            return row
        self.db.execute("UPDATE job_requests SET attempts=attempts+1, updated_at=? WHERE request_id=?",
                        (now(), request_id))
        steps = job_steps(row["job_id"], row["pickup"], row["dropoff"])
        mission_id = row["mission_id"]
        if getattr(self.client, "requires_mission_id", False) and not mission_id:
            # 처음 보내기 전에 A가 정한 mission_id를 읽어 기록에 저장 → 재전송에도 같은 값 (WEB_SIM.md)
            try:
                observed_mission_id = (await self.client.snapshot()).get("mission_id")
            except Exception as e:
                observed_mission_id, err = None, f"A 상태 조회 실패 ({type(e).__name__}: {e})"
            else:
                err = "A 상태에 mission_id가 없음"
            if observed_mission_id:
                self.db.execute(
                    "UPDATE job_requests SET mission_id=? WHERE request_id=? AND mission_id IS NULL "
                    f"AND status IN {_OPEN_SQL}", (observed_mission_id, request_id),
                )
            # 조회 중 다른 전송이 미션 ID 또는 최종 결과를 저장했을 수 있다.
            row = self.get_job_request(request_id)
            if row["status"] in FINAL_STATUSES:
                return row
            mission_id = row["mission_id"]
            if not mission_id:
                self._mark("job_requests", "request_id", request_id, "UNCONFIRMED", err)
                await self._changed()
                return self.get_job_request(request_id)
        try:
            if mission_id:
                await self.client.register_jobs(steps, self.start_waypoint_id, self.cost_revision, mission_id=mission_id)
            else:
                await self.client.register_jobs(steps, self.start_waypoint_id, self.cost_revision)
        except MissionConflict as e:
            self._settle_job(request_id, "CONFLICT", f"A 충돌: {e}")
        except MissionInputError as e:
            if (getattr(self.client, "duplicate_means_registered", False)
                    and "duplicate" in str(e) and row["attempts"] >= 1):
                # 이 job_id는 이 기록에서만 만들어짐 → 앞선 전송(응답 유실)이 이미 등록함
                self._settle_job(request_id, "ACCEPTED", f"이미 등록됨 (A: {e})")
            else:
                self._settle_job(request_id, "REJECTED", f"A 입력 오류: {e}")
        except MissionRecoveryPending as e:
            self._mark("job_requests", "request_id", request_id, "RECOVERY_PENDING", str(e) or "A 복구 확인 대기")
        except MissionTimeout as e:
            self._mark("job_requests", "request_id", request_id, "UNCONFIRMED", str(e) or "응답 시간 초과")
        except Exception as e:  # 통신 오류도 결과 미확인으로 취급
            self._mark("job_requests", "request_id", request_id, "UNCONFIRMED", f"{type(e).__name__}: {e}")
        else:
            self._settle_job(request_id, "ACCEPTED", "")
        await self._changed()
        return self.get_job_request(request_id)

    def _settle_job(self, request_id, status, reason):
        # SIM: 보내기 전에 저장한 mission_id를 그대로 둔다. MOCK: 수락되면 대역의 현재 미션을 적는다.
        mission_id = getattr(self.client, "mission_id", None) if status == "ACCEPTED" else None
        self.db.execute(
            "UPDATE job_requests SET status=?, mission_id=COALESCE(mission_id, ?), reason=?, last_error=NULL, updated_at=? "
            f"WHERE request_id=? AND status IN {_OPEN_SQL}",
            (status, mission_id, reason, now(), request_id),
        )

    def get_job_request(self, request_id: str) -> dict | None:
        return self.db.one("SELECT * FROM job_requests WHERE request_id=?", (request_id,))

    def list_job_requests(self, limit=100) -> list[dict]:
        return self.db.all("SELECT * FROM job_requests ORDER BY created_at DESC LIMIT ?", (limit,))

    # ------------------------------------------------------------------ 인계 요청
    async def request_handoff(self, mission_id: str, step_id: str) -> dict:
        """작업자가 '인계 완료'를 누름 → 새 event_id 발급."""
        blocking_event = (
            "SELECT event_id, status FROM handoff_events WHERE mission_id=? AND step_id=? "
            "AND status IN ('PENDING_SEND','UNCONFIRMED','RECOVERY_PENDING','ACCEPTED')"
        )
        eid = f"evt-{uuid.uuid4().hex[:12]}"
        t = now()
        # SQLite serializes the check and insert in one write, even across E processes.
        inserted = self.db.execute(
            "INSERT INTO handoff_events(event_id, mission_id, step_id, status, created_at, updated_at) "
            f"SELECT ?, ?, ?, 'PENDING_SEND', ?, ? WHERE NOT EXISTS ({blocking_event})",
            (eid, mission_id, step_id, t, t, mission_id, step_id),
        )
        if not inserted:
            existing = self.db.one(blocking_event + " LIMIT 1", (mission_id, step_id))
            if existing is None:
                raise RequestRejected(f"{step_id} 인계 기록이 갱신되었습니다. 최근 결과를 확인하세요")
            if existing["status"] == "ACCEPTED":
                raise RequestRejected(f"{step_id} 인계는 이미 A가 수락했습니다 ({existing['event_id']})")
            raise RequestRejected(
                f"{step_id} 인계 요청({existing['event_id']})의 결과를 아직 모릅니다. 새로 누르지 말고 재전송하세요"
            )
        # The first send must respect the same queue as retries. The last
        # drop-off can otherwise close the mission before an extra order arrives.
        if await self._still_held(self.get_handoff(eid), eid):
            self._mark("handoff_events", "event_id", eid, "UNCONFIRMED",
                       "앞선 요청 결과를 확인한 뒤 같은 인계 ID로 전송합니다")
            await self._changed()
            return self.get_handoff(eid)
        return await self._send_handoff(eid)

    async def retry_handoff(self, event_id: str) -> dict:
        """같은 event_id·mission_id·step_id 로 재전송."""
        row = self.get_handoff(event_id)
        if row and await self._still_held(row, event_id):
            return self.get_handoff(event_id)
        return await self._send_handoff(event_id)

    async def _send_handoff(self, event_id: str) -> dict:
        row = self.get_handoff(event_id)
        if row is None:
            raise KeyError(event_id)
        if row["status"] in FINAL_STATUSES:
            return row
        self.db.execute("UPDATE handoff_events SET attempts=attempts+1, updated_at=? WHERE event_id=?",
                        (now(), event_id))
        try:
            outcome = await self.client.handoff(row["event_id"], row["mission_id"], row["step_id"])
        except MissionConflict as e:
            self._mark("handoff_events", "event_id", event_id, "CONFLICT", f"A 충돌: {e}")
        except MissionInputError as e:
            self._mark("handoff_events", "event_id", event_id, "REJECTED", f"A 입력 오류: {e}")
        except MissionRecoveryPending as e:
            self._mark("handoff_events", "event_id", event_id, "RECOVERY_PENDING", str(e) or "A 복구 확인 대기")
        except MissionTimeout as e:
            self._mark("handoff_events", "event_id", event_id, "UNCONFIRMED", str(e) or "응답 시간 초과")
        except Exception as e:
            self._mark("handoff_events", "event_id", event_id, "UNCONFIRMED", f"{type(e).__name__}: {e}")
        else:
            status = {"accepted": "ACCEPTED", "rejected": "REJECTED", "conflict": "CONFLICT"}.get(outcome)
            if status is None:
                self._mark("handoff_events", "event_id", event_id, "UNCONFIRMED", f"알 수 없는 응답: {outcome!r}")
            else:
                self._mark("handoff_events", "event_id", event_id, status, None)
        await self._changed()
        return self.get_handoff(event_id)

    def get_handoff(self, event_id: str) -> dict | None:
        return self.db.one("SELECT * FROM handoff_events WHERE event_id=?", (event_id,))

    def list_handoffs(self, limit=100) -> list[dict]:
        return self.db.all("SELECT * FROM handoff_events ORDER BY created_at DESC LIMIT ?", (limit,))

    # ------------------------------------------------------------------ 재시작 복구
    def _open_requests(self):
        # Millisecond timestamps in existing databases can tie. Register an order
        # before a tied handoff so the last delivery cannot close it out.
        return self.db.all(
            "SELECT 'job_requests' AS kind, request_id AS id, job_id AS target, "
            "mission_id, status, created_at, rowid AS seq FROM job_requests "
            f"WHERE status IN {_OPEN_SQL} UNION ALL "
            "SELECT 'handoffs', event_id, step_id, mission_id, status, created_at, rowid "
            f"FROM handoff_events WHERE status IN {_OPEN_SQL} "
            "ORDER BY created_at, kind DESC, seq"
        )

    async def _still_held(self, row, key):
        if row["status"] in FINAL_STATUSES:
            return False
        mission = row["mission_id"]
        if row["status"] == "RECOVERY_PENDING":
            try:
                state = await self.client.snapshot()
                released = _released_mission(state)
                if "event_id" in row and (state.get("handoff_requires_run") or state.get("control_hold")):
                    return True
            except Exception:
                return True
            if not released or released != mission:
                return True
        # A new handoff or manual retry must not overtake an earlier request in the SIM queue.
        if getattr(self.client, "idempotent_resend", False):
            for pending in self._open_requests():
                if pending["id"] == key:
                    break
                if mission is None or pending["mission_id"] in (None, mission):
                    return True
        return False

    async def _replay(self, rows, state, *, polling=False, min_interval=None):
        counts = {"job_requests": 0, "handoffs": 0}
        blocked = set()
        released = _released_mission(state)
        handoff_held = state and (state.get("handoff_requires_run") or state.get("control_hold"))
        ordered_retries = getattr(self.client, "idempotent_resend", False)
        for row in rows:
            kind, key, mission = row["kind"], row["id"], row["mission_id"]
            # Keep unavailable records in intake order. Only startup can treat a
            # PENDING_SEND as interrupted. A live poll must leave it in flight.
            held = row["status"] == "RECOVERY_PENDING" and (
                not released or mission != released or (kind == "handoffs" and handoff_held)
            )
            if held or (polling and row["status"] == "PENDING_SEND"):
                if ordered_retries:
                    blocked.add(mission)
                continue
            # An unbound order could belong to any mission in this batch.
            if blocked and (mission is None or None in blocked or mission in blocked):
                # A skipped order without a mission may belong to the next handoff.
                blocked.add(mission)
                if row["status"] == "PENDING_SEND":
                    # Startup is the only path that selects interrupted sends.
                    # Make this one eligible for polling even if E stays up.
                    table, column = (("job_requests", "request_id") if kind == "job_requests"
                                     else ("handoff_events", "event_id"))
                    self.db.execute(f"UPDATE {table} SET status='UNCONFIRMED' "
                                    f"WHERE {column}=? AND status='PENDING_SEND'", (key,))
                continue
            if min_interval is not None:
                now_mono = time.monotonic()
                if now_mono - self._sync_tried.get(key, -1e9) < min_interval:
                    if ordered_retries:
                        blocked.add(mission)
                    continue
                self._sync_tried[key] = now_mono
            send = self._send_job if kind == "job_requests" else self._send_handoff
            result = await send(key)
            counts[kind] += 1
            if result["status"] in FINAL_STATUSES:
                self._sync_tried.pop(key, None)
            elif ordered_retries:
                blocked.add(result["mission_id"])
        return counts

    async def recover(self) -> dict:
        """Replay interrupted sends; release held ones only with a matching A snapshot."""
        rows = self._open_requests()
        state = None
        if any(row["status"] == "RECOVERY_PENDING" for row in rows):
            try:
                state = await self.client.snapshot()
            except Exception:
                pass  # Polling will check again; keep held records in SQLite.
        return await self._replay(rows, state)

    async def sync_with_a(self, a_state: dict, min_interval: float = 2.0) -> int:
        """Reconcile eligible records in intake order, preserving the original IDs."""
        if not a_state or not a_state.get("mission_id"):
            return 0
        mission = a_state["mission_id"]
        done_steps = {s["step_id"] for s in a_state.get("steps", []) if s.get("status") == "completed"}
        a_jobs = {j["job_id"] for j in a_state.get("jobs", [])}
        idempotent = getattr(self.client, "idempotent_resend", False)
        needs_mission = getattr(self.client, "requires_mission_id", False)

        def due(row):
            if row["mission_id"] not in (None, mission):
                return False
            if row["status"] != "UNCONFIRMED":
                return True  # _replay preserves the place of held or in-flight records.
            if row["kind"] == "handoffs":
                return row["mission_id"] == mission and (idempotent or row["target"] in done_steps)
            return (row["target"] in a_jobs or (needs_mission and row["mission_id"] is None)
                    or (idempotent and row["mission_id"] == mission))

        counts = await self._replay(filter(due, self._open_requests()), a_state,
                                    polling=True, min_interval=min_interval)
        return sum(counts.values())

    # ------------------------------------------------------------------
    def _mark(self, table, key_col, key, status, error):
        """결과가 아직 열린 상태(전송 중·미확인·복구 대기)일 때만 갱신한다.

        같은 ID 전송이 겹치면(예: 재전송 중 이전 전송의 타임아웃이 늦게 도착) 먼저 저장된
        최종 결과(ACCEPTED·REJECTED·CONFLICT)를 늦게 끝난 전송이 덮어쓰지 않는다.
        A도 같은 ID에는 처음 결과를 다시 돌려주므로(INTERFACES §5.3) 처음 받은 최종 결과를 유지한다.
        """
        self.db.execute(
            f"UPDATE {table} SET status=?, last_error=?, updated_at=? WHERE {key_col}=? AND status IN {_OPEN_SQL}",
            (status, error, now(), key),
        )
