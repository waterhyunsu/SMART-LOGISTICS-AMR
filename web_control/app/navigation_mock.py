"""강의실 무적재 이동 API v1의 A 쪽 MOCK (E 로컬 전용).

기준: docs/REAL_NAVIGATION_API.md · docs/real_navigation.openapi.yaml (main 6f07b63, [초안-팀합의필요]).
A의 실제 HTTP 서버·ROS·실차에 연결하지 않는다. 네 경로의 HTTP 상태와 본문 모양을 그대로 돌려준다:
    context()            → GET  /v1/navigation/context
    submit(body)         → POST /v1/navigation/commands
    get(command_id)      → GET  /v1/navigation/commands/{command_id}
    cancel(command_id)   → POST /v1/navigation/commands/{command_id}/cancel
각 메서드는 (HTTP 상태, JSON 본문)을 돌려준다. 결과를 모르는 경우(시간 초과·유실)는 NavUnknown 을 던진다.

판정 규칙은 experiments/classroom_prep/operator/operator_mock.py (A 초안)를 따르고, v1 문서에 맞춰
revision·취소·context·retired_command·HTTP 오류를 더했다. 아래 fixture_* 는 진행자가 A·D 사건을 흉내 내는 시험 조작이다.
"""
import asyncio
import re
import threading
import uuid

ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
TERMINAL = {"ARRIVED", "FAILED", "CANCELED", "CLOSED_UNCONFIRMED"}
CANCELLABLE = {"ACCEPTED", "NAVIGATING", "WAITING_OBSTACLE"}
MAP = "classroom-example-01"
# 화면 개발용 합성 좌표 (문서 예시). 실제 지도·지점 좌표와 섞지 않는다
POSES = {"HOME": {"frame_id": "map", "x_m": 2.2, "y_m": 2.35, "yaw_rad": 0.0},
         "S1": {"frame_id": "map", "x_m": 4.6, "y_m": 2.35, "yaw_rad": 0.0}}


class NavUnknown(Exception):
    """결과 미확인 (시간 초과·응답 유실). E는 503 unconfirmed/result_unknown 으로 바꾼다."""


def _err(error, reason):
    return {"error": error, "reason": reason}


class MockNavigationA:
    def __init__(self, logistics_busy=lambda: False, waypoints=("S1", "HOME")):
        self.lock = threading.Lock()
        self.logistics_busy = logistics_busy      # 물류 미션이 기체를 쓰는 중인지 (같은 기체 동시 점유 금지)
        self.waypoints = list(waypoints)
        self.reset()

    # ------------------------------------------------------------ 상태
    def reset(self):
        self.mode = "MOCK"
        self.map_revision = MAP
        self.pose = dict(POSES["HOME"])
        self.ready = False          # 현장 준비 확인 (C·D 준비, 정지 수단 등)
        self.verified = False       # 직전 명령 이후 A가 소유권·정지를 확인함
        self.cancel_enabled = True  # REAL 에서는 취소 경로 검증 전까지 항상 거짓
        self.rows = {}              # command_id → 영수증 dict (revision 포함)
        self.refusals = {}          # command_id → (waypoint, map, http, reason)
        self.retired = set()
        self.active = None
        self.accepts = 0            # 접수(=D 송신 예약) 건수. 승인·정지 확인이 없거나 점유 중이면 늘지 않아야 한다
        self.delay_next = 0.0
        self.drop_next = False
        self.unavailable = False

    def _receipt(self, cid):
        return dict(self.rows[cid])

    def _bump(self, cid, state):
        r = self.rows[cid]
        if r["state"] != state:
            r["state"], r["revision"] = state, r["revision"] + 1

    def _blocked(self):
        if self.active:
            return "review" if self.rows[self.active]["state"] == "REVIEW" else "owner_busy"
        if self.logistics_busy():
            return "owner_busy"
        if not (self.ready and self.verified) or self.pose is None or not self.map_revision:
            return "not_ready"
        return None

    def _can_cancel(self):
        return bool(self.active and self.cancel_enabled and self.rows[self.active]["state"] in CANCELLABLE)

    async def _transport(self):
        """결함 주입: 불통이면 A에 닿지 않음 (처리 안 함)."""
        if self.unavailable:
            raise NavUnknown("unavailable")

    async def _reply(self, out):
        """A가 처리한 **뒤** 응답만 늦게(delay) 또는 사라짐(drop). E가 먼저 시간 초과하면 결과 미확인."""
        if self.delay_next:
            d, self.delay_next = self.delay_next, 0.0
            await asyncio.sleep(d)
        if self.drop_next:
            self.drop_next = False
            raise NavUnknown("response lost")
        return out

    # ------------------------------------------------------------ 네 경로
    async def context(self):
        await self._transport()
        with self.lock:
            blocked = self._blocked()
            body = {"mode": self.mode, "map_revision": self.map_revision,
                    "waypoints": list(self.waypoints) if self.map_revision else [],
                    "current_pose": dict(self.pose) if self.pose else None,
                    "ready": blocked is None, "blocked_reason": blocked,
                    "active_command_id": self.active, "can_cancel": self._can_cancel()}
        return await self._reply((200, body))

    async def submit(self, body):
        await self._transport()
        with self.lock:
            out = self._submit(body)
        return await self._reply(out)

    def _submit(self, body):
        if not isinstance(body, dict) or set(body) != {"command_id", "waypoint_id", "map_revision"}:
            return 422, _err("invalid_input", "invalid_request")
        cid, wp, mp = body["command_id"], body["waypoint_id"], body["map_revision"]
        if not isinstance(cid, str) or not ID_RE.match(cid):
            return 422, _err("invalid_input", "invalid_id")
        if not all(isinstance(v, str) and v.strip() for v in (wp, mp)):
            return 422, _err("invalid_input", "invalid_request")
        if cid in self.retired:
            return 409, _err("conflict", "retired_command")
        old = self.rows.get(cid)
        if old is not None:   # 같은 ID: 같은 내용이면 최신 영수증, 다르면 충돌 (이전 결과를 덮어쓰지 않음)
            if (wp, mp) != (old["waypoint_id"], old["map_revision"]):
                return 409, _err("conflict", "command_id_conflict")
            return 200, self._receipt(cid)
        ref = self.refusals.get(cid)
        if ref is not None:   # 저장된 거절은 같은 ID에 그대로
            if (wp, mp) != ref[:2]:
                return 409, _err("conflict", "command_id_conflict")
            return ref[2], _err("conflict", ref[3])
        # 새 요청: 지도·지점 → 현장 준비·승인 → 점유 순서 (늦게 온 중복이 바쁜 시간 뒤에 출발하지 않도록 거절도 저장)
        reason = None
        if mp != self.map_revision or wp not in self.waypoints:
            reason = "unknown_stop_or_map"
        elif not (self.ready and self.verified) or self.pose is None:
            reason = "not_ready"
        elif self.active or self.logistics_busy():
            reason = "owner_busy"
        if reason:
            self.refusals[cid] = (wp, mp, 409, reason)
            return 409, _err("conflict", reason)
        self.rows[cid] = {"command_id": cid, "waypoint_id": wp, "map_revision": mp,
                          "goal_uuid": uuid.uuid4().hex, "state": "ACCEPTED", "revision": 1}
        self.active = cid
        self.accepts += 1
        return 200, self._receipt(cid)

    def _lookup(self, cid):
        if not isinstance(cid, str) or not ID_RE.match(cid):
            return 422, _err("invalid_input", "invalid_id")
        if cid in self.retired:
            return 409, _err("conflict", "retired_command")
        if cid in self.rows:
            return 200, self._receipt(cid)
        if cid in self.refusals:
            ref = self.refusals[cid]
            return ref[2], _err("conflict", ref[3])
        return 404, _err("not_found", "unknown_command")

    async def get(self, cid):
        await self._transport()
        with self.lock:
            out = self._lookup(cid)
        return await self._reply(out)

    async def cancel(self, cid):
        await self._transport()
        with self.lock:
            st, body = self._lookup(cid)
            if st == 200:
                r = self.rows[cid]
                if r["state"] in TERMINAL or r["state"] in ("CANCELING", "REVIEW"):
                    pass                                   # 이미 확정·처리 중 → 현재 영수증
                elif cid == self.active and self._can_cancel():
                    self._bump(cid, "CANCELING")           # 취소 의도를 먼저 저장. 정지·CANCELED 는 아직 확정 아님
                    body = self._receipt(cid)
                else:
                    st, body = 409, _err("conflict", "cancel_unavailable")
        return await self._reply((st, body))

    # ------------------------------------------------------------ 진행자 조작 (A·D 사건 흉내)
    def fixture_ready(self, ok=True):
        """현장 준비 확인 + A 검토 완료 (operator_mock: observe_readiness + review_idle)."""
        with self.lock:
            self.ready = bool(ok)
            if not ok:
                self.verified = False
                if self.active and self.rows[self.active]["state"] not in TERMINAL:
                    self._bump(self.active, "REVIEW")
            elif not self.active:
                self.verified = True

    def fixture_dispatch(self):
        """D가 일치하는 목표를 수락해 주행 시작."""
        with self.lock:
            if self.active and self.rows[self.active]["state"] in ("ACCEPTED", "WAITING_OBSTACLE"):
                self._bump(self.active, "NAVIGATING")
                return True
            return False

    def fixture_obstacle(self, on=True):
        with self.lock:
            if self.active and self.rows[self.active]["state"] in ("NAVIGATING", "WAITING_OBSTACLE"):
                self._bump(self.active, "WAITING_OBSTACLE" if on else "NAVIGATING")
                return True
            return False

    def fixture_result(self, cid, goal_uuid, outcome, stop_confirmed=True):
        """D 최종 결과. outcome: ARRIVED / FAILED / CANCELED / CONFLICT(모순·불명확).
        UUID·활성 명령이 다르거나 REVIEW 이후면 무시. 취소 중 도착은 같은 목표의 검증된 결과(도착)로 판정.
        FAILED·CANCELED 는 정지·D 활성 목표 부재 확인(stop_confirmed)이 있어야 확정, 아니면 REVIEW."""
        with self.lock:
            r = self.rows.get(cid)
            if (r is None or cid != self.active or r["goal_uuid"] != goal_uuid
                    or r["state"] in TERMINAL or r["state"] == "REVIEW"):
                return False
            if outcome == "ARRIVED":
                self._bump(cid, "ARRIVED")
                self.pose = dict(POSES.get(r["waypoint_id"], self.pose or POSES["HOME"]))
                self.active = None
            elif outcome in ("FAILED", "CANCELED") and stop_confirmed:
                if outcome == "CANCELED" and r["state"] != "CANCELING":
                    self._bump(cid, "REVIEW")              # 취소하지 않았는데 취소 결과 → 모순
                    return True
                self._bump(cid, outcome)
                self.active = None
                self.verified = False                      # 다음 이동은 새 준비 확인·승인 필요
            else:
                self._bump(cid, "REVIEW")
                self.verified = False
            return True

    def fixture_restart(self):
        """A 재시작: 같은 장부, 미완료 명령은 REVIEW. 늦은 도착만으로 풀지 않는다."""
        with self.lock:
            self.ready = self.verified = False
            if self.active and self.rows[self.active]["state"] not in TERMINAL:
                self._bump(self.active, "REVIEW")

    def fixture_close_review(self):
        """현장 정지·D 활성 목표 부재를 확인하고 A가 결과 미확인으로 종결."""
        with self.lock:
            if self.active and self.rows[self.active]["state"] == "REVIEW":
                self._bump(self.active, "CLOSED_UNCONFIRMED")
                self.active = None
                self.pose = None                           # 실제 위치 다시 확인 전까지 미확인
                return True
            return False

    def fixture_retire(self, cid):
        """기록이 없는 ID만 영속 차단 (최초 요청 유실 후 담당자 종결)."""
        with self.lock:
            if cid in self.rows or cid in self.refusals or not ID_RE.match(cid or ""):
                return False
            self.retired.add(cid)
            return True

    def fixture_pose(self, known=True):
        with self.lock:
            self.pose = dict(POSES["HOME"]) if known else None

    def fixture_map(self, revision):
        with self.lock:
            self.map_revision = revision

    def state(self):
        with self.lock:
            return {"mode": self.mode, "ready": self.ready, "verified": self.verified, "active": self.active,
                    "accepts": self.accepts, "cancel_enabled": self.cancel_enabled, "pose": self.pose,
                    "map_revision": self.map_revision, "rows": {k: dict(v) for k, v in self.rows.items()},
                    "refusals": {k: v[3] for k, v in self.refusals.items()}, "retired": sorted(self.retired),
                    "logistics_busy": bool(self.logistics_busy())}
