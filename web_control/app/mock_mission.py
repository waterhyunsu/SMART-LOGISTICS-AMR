"""A(Mission Manager) 테스트 대역 — MOCK 전용. ⚠ 운영 코드가 아니다.

A가 연결되기 전 E의 기능(요청·기록·재전송·화면)을 검증하기 위한 대역이다.
A의 실제 코드와 같은 이름·순서·결과 값을 쓴다 (2026-11-23 main 92ce3eb 기준).
  - ros2_ws/src/mission_manager/mission_manager/contract.py   add_steps, request, apply, start_next, arrive,
                                                              confirm, handoff, start_home_return, arrive_home
  - ros2_ws/src/mission_manager/mission_manager/node.py       register_jobs, claim_next_goal, mission_status,
                                                              step_status, job_status, current_goal, plan_status
  - ros2_ws/src/mission_manager/mission_manager/persistence.py 복구 중 새 인계 → RecoveryPending

기본 시연에서는 첫 접수 후 두 칸과 운행 준비를 확인해 배차한다.
센서를 끈 시험에서는 기존 수동 실행 요청을 유지한다.

A와 다른 점 (대역이라 단순화):
  - 자동 배차 시 C의 방문 순서 계산에 MOCK 직선 거리를 사용한다. 기존 수동 시험 대역은 고정 순서를 쓴다.
  - 주행(D)은 지점 사이를 일정 시간에 걸쳐 이동한 것으로 흉내만 낸다.
  - 미션 ID는 실행마다 하나다 (A는 DB 하나 = 미션 하나, 기본 uuid4).

가상 적재함 2칸 (MOCK 전용, 실물 적외선 센서 도착 전 화면 시연용):
  A 게이트웨이 snapshot 의 선택 필드 bag_slots 와 같은 이름·의미 (개발 요청서 §3):
    jobs[i]        i+1번 칸에 인계가 확정된 주문 ID (None = 미배정). 수락된 적재 → 기록, 수락된 하역 → 비움
    occupied[i]    센서 값 True 감지 / False 비어 있음 / None 미확인
    target_slot    지금 인계 대상 칸 (1, 2 또는 None). 적재: 첫 빈 칸, 하역: 그 주문이 든 칸
    handoff_ready  센서 조건 (적재: 대상 칸 감지, 하역: 대상 칸 비어 있음)
    dispatch_ready 모든 칸이 배정과 일치 (출발 전 적재 대조). 주행 승인과 별개
    alarm          대상 칸 밖에서 배정과 다른 센서 값 (예상 밖 변경)
  규칙은 A PR #32 (node.slot_status·handoff·claim_next_goal) 와 같게 맞춘다:
    - handoff_ready: 대기 중, 복구 아님, 두 칸 값이 '인계 후 기대값'과 정확히 일치 (다른 칸 미확인이면 False)
    - 인계는 handoff_ready 일 때만 수락 (아니면 rejected), 출발·실행 요청은 dispatch_ready 일 때만
  sensor_auto=True 이면 도착 뒤 잠시 후 직원이 넣은/꺼낸 것처럼 대상 칸 값을 바꾼다 (MOCK 편의).
  bag_sensors=False(기본, A monitor_bag_slots 기본값과 같음) 이면 bag_slots 를 내보내지 않는다 → 기존 수동 인계.

결함 주입 (테스트·시연용):
  drop_next_ack     : 다음 요청을 **처리한 뒤** 응답을 잃어버린다 (MissionTimeout)
  timeout_next      : 다음 요청을 **처리하지 않고** 타임아웃
  recovery_required : A 재시작 후 복구 확인 중 상태. A persistence.py 와 같게
                      이미 처리한 event_id 는 저장된 결과를 돌려주고, 새 event_id 는 MissionRecoveryPending
"""
import asyncio
import math
import time
from uuid import uuid4
from graphlib import CycleError, TopologicalSorter

from .mission_client import DROPOFF, PICKUP, MissionConflict, MissionInputError, MissionRecoveryPending, MissionTimeout

ROBOT_SPEED = 0.22  # m/s


def _new_run_id() -> str:
    """실행마다 전체 UUID(16진수 32자리)를 쓴다. 같은 DB로 재시작한 이전 실행과 미션 ID가 겹치지 않게 한다.
    (시각·짧은 무작위 조합은 같은 초에 재시작하면 앞자리가 겹칠 수 있어 쓰지 않는다 — PR #18 리뷰)"""
    return uuid4().hex.upper()


class MockMissionManager:
    def __init__(self, waypoints: dict, speed_scale: float = 4.0, auto_run: bool = True,
                 run_id: str | None = None, bag_sensors: bool = False):
        # 실행마다 다른 run_id를 미션 ID에 넣는다. 같은 DB로 MOCK 서버를 재시작해도 새 미션 ID가
        # 이전 실행의 인계 기록과 겹쳐 409로 막히지 않게 한다. run_id="" 이면 접두어 없음(테스트용).
        self.run_id = _new_run_id() if run_id is None else run_id
        self.mission_id = f"MISSION-MOCK-{self.run_id}" if self.run_id else "MISSION-MOCK"
        self.wps = waypoints
        self.scale = speed_scale
        self.auto_run = auto_run
        self.auto_dispatch = False
        self.can_dispatch = lambda: True
        self.hold_id = None
        # ---- A contract.MissionState 와 같은 필드
        self.steps: dict[str, dict] = {}            # step_id → TaskStep (등록 순서 유지)
        self.completed: set[str] = set()
        self.current: str | None = None
        self.waiting = False
        self.order: list[str] = []
        self.active_version = 0
        self.cost_revision: str | None = None
        self.latest_request_id = 0
        self.home_status = "away"
        self.handoff_results: dict[str, tuple[str, str]] = {}  # event_id → (step_id, outcome)
        # ---- A node 와 같은 필드
        self.plan_status = "idle"
        self.candidate: list[str] | None = None     # 운행 중 받은 계획 (현재 단계 인계 후 적용)
        self.recovery_required = False
        self.run_authorized = False   # A의 배차 허용 여부
        self.ready = True             # 준비 상태 (MOCK: 결함 주입으로 False 가능)
        # ---- 검증용
        self.handoff_accept_count: dict[str, int] = {}   # 단계별 완료 전이 횟수
        # ---- 로봇 흉내
        self.at_wp = "HOME" if "HOME" in waypoints else next(iter(waypoints))
        self.robot = dict(self._xy(self.at_wp))
        self.move: dict | None = None
        # ---- 가상 적재함 (MOCK 전용)
        self.bag_sensors = bag_sensors
        self.sensor_auto = True
        self._attempt_id = None
        self._occupied_since = None
        self._alert_ids = {}
        self._alert_clock = time.monotonic
        self.slot_jobs: list[str | None] = [None, None]
        self.occupied: list[bool | None] = [False, False]
        self.slot_alarm = False      # A 44ecf8b: 이동 중 바뀐 칸 경보는 두 칸이 배정과 정확히 같아질 때까지 남는다
        self._arrived_at: float | None = None
        # ---- 다음 운행 (MOCK 선택 기능, 기본 꺼짐 — 실제 A 는 노드 하나에 미션 하나): 초 단위.
        # 모든 인계를 마치고 HOME 에 있고 두 칸이 비었으면 그만큼 '운행 종료'를 보인 뒤 새 mission_id 로 빈 미션을 연다
        self.next_mission_after: float | None = None
        self._done_at: float | None = None
        # ---- 결함 주입
        self.drop_next_ack = False
        self.timeout_next = False
        self._task: asyncio.Task | None = None

    # ---------------------------------------------------------------- 수명
    async def start(self):
        if self.auto_run:
            self._task = asyncio.create_task(self._loop())

    async def stop(self):
        if self._task:
            self._task.cancel()

    def _fault(self, process):
        """process(): 실제 처리. drop_next_ack 면 처리 후 응답 유실."""
        if self.timeout_next:
            self.timeout_next = False
            raise MissionTimeout("[MOCK] 응답 시간 초과 (A는 처리하지 않음)")
        result = process()
        if self.drop_next_ack:
            self.drop_next_ack = False
            raise MissionTimeout("[MOCK] 응답 유실 (A는 이미 처리함)")
        return result

    # ---------------------------------------------------------------- MissionClient 구현
    duplicate_means_registered = True   # A register_jobs는 같은 job_id 재전송을 'duplicate' 오류로 거부한다 (MOCK 한정 해석)

    async def register_jobs(self, steps, start_waypoint_id, cost_revision, mission_id=None):
        if mission_id is not None and mission_id != self.mission_id:
            raise MissionConflict("이전 운행에서 보낸 주문입니다")
        return self._fault(lambda: self._register_jobs(steps, start_waypoint_id, cost_revision))

    async def handoff(self, event_id, mission_id, step_id):
        return self._fault(lambda: self._handoff(event_id, mission_id, step_id))

    async def request_mission_run(self, mission_id):
        return self._fault(lambda: self._request_mission_run(mission_id))

    async def snapshot(self):
        self._maybe_next_mission()
        return self._snapshot()

    def _maybe_next_mission(self):
        if self.next_mission_after is None or self.hold_id:
            return
        idle_home = (self.work_completed and self.home_status == "home" and not self.waiting and not self.recovery_required
                     and (not self.bag_sensors or all(o is False for o in self.occupied)))
        if not idle_home:
            self._done_at = None
            return
        if self._done_at is None:
            self._done_at = time.monotonic()
            return
        if time.monotonic() - self._done_at < self.next_mission_after:
            return
        self.run_id = _new_run_id()
        self.mission_id = f"MISSION-MOCK-{self.run_id}"
        self.steps, self.completed, self.current, self.waiting, self.order = {}, set(), None, False, []
        self.candidate, self.plan_status, self.run_authorized = None, "idle", False
        self.handoff_accept_count = {}
        self.slot_jobs, self.slot_alarm, self._arrived_at, self._done_at = [None, None], False, None, None

    def _may_release(self):
        if not self.ready or self.recovery_required or not self.bag_sensors or not self.can_dispatch():
            return False
        slots = self.bag_slots()
        return slots["dispatch_ready"] or (self.waiting and slots["handoff_ready"])

    async def hold(self, mission_id):
        if mission_id != self.mission_id or not self.auto_dispatch or self.mission_status == "completed":
            raise MissionConflict("현재 자동 운행을 확인하세요")
        self.hold_id = self.hold_id or uuid4().hex
        self.run_authorized = False
        # 원래 구간과 진행률을 유지해야 정지 중에도 지도에서 같은 위치에 보인다.
        return {"outcome": "accepted", "hold_id": self.hold_id}

    async def release(self, mission_id, hold_id):
        if (not self.hold_id or mission_id != self.mission_id or hold_id != self.hold_id
                or not self._may_release()):
            raise MissionConflict("최신 정지 상태와 적재함을 확인하세요")
        self.hold_id = None
        # 마지막 인계 직후에는 HOME 목표를 아직 할당하지 않았을 수도 있다.
        if self.mission_status == "returning_home":
            self.run_authorized = True
        elif self.steps and self._request_mission_run(mission_id)["outcome"] != "accepted":
            self.hold_id = hold_id
            raise MissionConflict("출발 조건을 확인하세요")
        if self.move:
            self.move["t0"] = time.monotonic() - self.move.get("progress", 0.0) * self.move["dur"]
        return {"outcome": "accepted"}

    def _start_if_ready(self):
        if (self.auto_dispatch and self.steps and not self.current and not self.completed
                and not self.run_authorized and not self.hold_id and self._may_release()):
            self._request_mission_run(self.mission_id)

    # ---------------------------------------------------------------- 미션 실행 요청 (문서 기준)
    def _request_mission_run(self, mission_id):
        if not isinstance(mission_id, str) or not mission_id.strip():
            raise MissionInputError("mission_id must be a nonempty string")
        if mission_id != self.mission_id:
            return {"outcome": "rejected", "reason": "다른 미션"}
        if self.hold_id or (self.auto_dispatch and not self.can_dispatch() and not self.run_authorized):
            return {"outcome": "rejected", "reason": "관제 정지 또는 다른 운행 중"}
        if self.work_completed:
            return {"outcome": "rejected", "reason": "이미 완료된 미션"}   # 완료 뒤에는 실행 허용 여부와 관계없이 거부
        if not self.waiting and not self.payload_ready():
            return {"outcome": "rejected", "reason": "check both bag sensors before dispatch"}
        if self.run_authorized:
            return {"outcome": "accepted", "reason": "이미 실행 중"}   # 같은 요청 재전송 → 같은 결과
        if self.recovery_required:
            return {"outcome": "rejected", "reason": "재시작 후 복구 확인 중"}
        if not self.steps:
            return {"outcome": "rejected", "reason": "등록된 작업 없음"}
        if not self.ready:
            return {"outcome": "rejected", "reason": "준비 상태 미확인 (INTERFACES §4.6)"}
        self.run_authorized = True
        return {"outcome": "accepted", "reason": ""}

    # ---------------------------------------------------------------- A node.register_jobs
    def _register_jobs(self, steps, start_waypoint_id, cost_revision):
        """Order intake boundary; while busy, plan from the current destination."""
        if self.work_completed:
            raise MissionInputError("mission has reached its HOME return or completion phase")
        if self.current:
            start_waypoint_id = self.steps[self.current]["waypoint_id"]
        if not start_waypoint_id.strip() or not cost_revision.strip():
            raise MissionInputError("missing start waypoint or cost revision")
        self._add_steps(steps)
        version = self._request_plan(cost_revision)
        self._start_if_ready()
        return version

    def _add_steps(self, steps):
        """A contract.add_steps: 수거·전달 쌍을 한 번에 검증한 뒤 등록."""
        additions, jobs = {}, {}
        known_jobs = {s["job_id"] for s in self.steps.values()}
        for step in steps:
            if not all(str(step.get(k, "")).strip() for k in ("job_id", "step_id", "waypoint_id")):
                raise MissionInputError("missing job, step or waypoint ID")
            if step["step_id"] in self.steps or step["step_id"] in additions or step["job_id"] in known_jobs:
                raise MissionInputError("duplicate job or step")
            pair = jobs.setdefault(step["job_id"], {})
            if step["kind"] in pair or step["kind"] not in (PICKUP, DROPOFF):
                raise MissionInputError("invalid or repeated step kind")
            pair[step["kind"]] = step
            additions[step["step_id"]] = dict(step, prerequisite_ids=list(step.get("prerequisite_ids", [])))
        for pair in jobs.values():
            pickup, dropoff = pair.get(PICKUP), pair.get(DROPOFF)
            if not pickup or not dropoff or pickup["step_id"] not in dropoff.get("prerequisite_ids", []):
                raise MissionInputError("delivery requires its own pickup")
        for step in additions.values():
            if not set(step["prerequisite_ids"]) <= self.steps.keys() | additions.keys():
                raise MissionInputError("unknown prerequisite")
        try:
            TopologicalSorter({k: s["prerequisite_ids"] for k, s in additions.items()}).prepare()
        except CycleError as e:
            raise MissionInputError("cyclic prerequisites") from e
        pending = self.steps.keys() - self.completed - {self.current}
        if self.auto_dispatch and len(pending) + len(additions) > 8:
            raise MissionInputError("남은 작업이 8단계를 초과합니다")
        self.steps.update(additions)

    def _request_plan(self, cost_revision):
        """A node.request_plan + MOCK 최적화: 남은 단계를 등록 순서대로. 운행 중이면 보류(deferred)."""
        self.latest_request_id += 1
        self.cost_revision = cost_revision
        remaining = [s for s in self.steps if s not in self.completed and s != self.current]
        if self.auto_dispatch:
            remaining = self._optimized_order(remaining)
        elif self.bag_sensors:
            remaining = self._two_slot_order(remaining)
        if self.current:
            self.candidate, self.plan_status = remaining, "deferred"
        else:
            self._apply(remaining)
        return self.latest_request_id

    def _optimized_order(self, remaining):
        # ROS 없이 web_control에서 실행할 때도 저장소의 순수 Python 계산기를 공유한다.
        from importlib.util import find_spec
        if find_spec("route_optimizer") is None:
            from pathlib import Path
            import sys
            sys.path.append(str(Path(__file__).resolve().parents[2] / "ros2_ws/src/route_optimizer"))
        from route_optimizer.planner import find_best_order

        start = self.steps[self.current]["waypoint_id"] if self.current else self.at_wp
        waypoints = {key: self.steps[key]["waypoint_id"] for key in remaining}
        points = set(waypoints.values()) | {start, "HOME"}
        costs = {(a, b): math.dist(tuple(self._xy(a).values()), tuple(self._xy(b).values()))
                 for a in points for b in points}
        done = self.completed | ({self.current} if self.current else set())
        delta = {k: 1 if s["kind"] == PICKUP else -1 for k, s in self.steps.items()}
        aboard = sum(delta[k] for k in done)

        def fits(order):
            count = aboard
            for key in order:
                count += delta[key]
                if not 0 <= count <= 2:
                    return False
            return True

        order, _ = find_best_order(
            waypoints, {k: self.steps[k]["prerequisite_ids"] for k in remaining},
            costs, start, satisfied=done, order_allowed=fits, return_to="HOME")
        return list(order)

    def _two_slot_order(self, remaining):
        """두 칸 모드 MOCK 계획: 칸이 남으면 수거를 먼저, 꽉 차면 실은 주문부터 전달 (C 최적화 대신 단순 규칙).
        두 칸을 모두 채운 뒤 한 칸씩 비우는 시연(요청서 §4-2)이 MOCK에서도 나오게 한다."""
        done = set(self.completed) | ({self.current} if self.current else set())
        onboard = [self.steps[s]["job_id"] for s in done if self.steps[s]["kind"] == PICKUP
                   and f'{self.steps[s]["job_id"]}-DROPOFF' not in done]
        left, out = list(remaining), []
        while left:
            pick = next((s for s in left if self.steps[s]["kind"] == PICKUP), None)
            drop = next((s for s in left if self.steps[s]["kind"] == DROPOFF and self.steps[s]["job_id"] in onboard), None)
            nxt = pick if pick and len(onboard) < 2 else drop or pick or left[0]
            if nxt == pick:   # 같은 지점에 실은 짐 하역이 있으면 하역 먼저 (그 지점에서 꺼낸 뒤 싣는다)
                here = next((s for s in left if self.steps[s]["kind"] == DROPOFF and self.steps[s]["job_id"] in onboard
                             and self.steps[s]["waypoint_id"] == self.steps[pick]["waypoint_id"]), None)
                nxt = here or nxt
            left.remove(nxt); out.append(nxt)
            job = self.steps[nxt]["job_id"]
            onboard.append(job) if self.steps[nxt]["kind"] == PICKUP else onboard.remove(job) if job in onboard else None
        return out

    def _apply(self, order):
        self.order = list(order)
        self.active_version += 1
        self.candidate = None
        self.plan_status = "applied"

    # ---------------------------------------------------------------- A 상태 전이
    @property
    def work_completed(self):
        return bool(self.steps) and self.completed == self.steps.keys()

    @property
    def mission_status(self):
        if self.recovery_required:
            return "recovery_required"
        if self.work_completed:
            return "completed" if self.home_status == "home" else "returning_home"
        return "active" if self.steps else "idle"

    def step_status(self, step_id):
        if step_id not in self.steps:
            raise KeyError(step_id)
        if step_id in self.completed:
            return "completed"
        if step_id == self.current:
            return "waiting_confirmation" if self.waiting else "executing"
        return "pending"

    def job_status(self, job_id):
        statuses = [self.step_status(sid) for sid, s in self.steps.items() if s["job_id"] == job_id]
        if not statuses:
            raise KeyError(job_id)
        if all(x == "completed" for x in statuses):
            return "completed"
        return "active" if any(x != "pending" for x in statuses) else "pending"

    def current_goal(self):
        if self.current is not None:
            return {**({"attempt_id": self._attempt_id} if self.bag_sensors else {}),
                    "mission_id": self.mission_id, "step_id": self.current, "plan_version": self.active_version,
                    "waypoint_id": self.steps[self.current]["waypoint_id"]}
        if self.home_status == "returning":
            return {"mission_id": self.mission_id, "step_id": None, "plan_version": self.active_version,
                    "waypoint_id": "HOME"}
        return None

    def claim_next_goal(self):
        """A node.claim_next_goal: 다음 목표 하나를 선점 (D 어댑터 역할을 MOCK 주행이 대신 호출)."""
        if not self.run_authorized:          # 문서 기준: 실행 허용 전에는 목표를 넘기지 않음
            return None
        if not self.payload_ready() or self.recovery_required or self.current_goal() is not None:
            return None
        if self.candidate is not None:
            self._apply(self.candidate)
        if self.order:
            self.current = self.order.pop(0)
            self._attempt_id = uuid4().hex if self.bag_sensors else None
            self._alert_ids.clear()
            self._occupied_since = None
        elif self.mission_status == "returning_home" and self.home_status == "away":
            self.home_status = "returning"
        return self.current_goal()

    def arrive(self, step_id):
        """D의 도착 결과 주입 (A contract.arrive)."""
        if not self.current or self.current != step_id:
            return False
        self.waiting = True
        self._track_unloading()
        self._arrived_at = time.monotonic()
        self.at_wp = self.steps[step_id]["waypoint_id"]
        self.robot, self.move = dict(self._xy(self.at_wp)), None
        return True

    def arrive_home(self):
        if self.home_status != "returning":
            return False
        self.home_status = "home"
        if self.auto_dispatch:
            self.run_authorized = False
        self.at_wp = "HOME"
        self.robot, self.move = dict(self._xy("HOME")), None
        return True

    def _confirm(self, mission_id, step_id):
        if mission_id != self.mission_id or step_id != self.current or not self.waiting:
            return False
        self.completed.add(step_id)
        self.handoff_accept_count[step_id] = self.handoff_accept_count.get(step_id, 0) + 1
        self.home_status = "home" if self.steps[step_id]["waypoint_id"] == "HOME" else "away"
        self.current, self.waiting = None, False
        return True

    def _handoff(self, event_id, mission_id, step_id):
        # A node.handoff: 빈 식별자는 입력 오류
        if not all(isinstance(v, str) and v.strip() for v in (event_id, mission_id, step_id)):
            raise MissionInputError("event_id, mission_id and step_id must be nonempty strings")
        # A persistence.handoff_transition: 원장에 없는 새 이벤트는 복구 확인 중이면 처리하지 않는다
        if event_id not in self.handoff_results and self.recovery_required:
            raise MissionRecoveryPending("[MOCK] A 재시작 후 외부 확인 대기 — 새 인계는 아직 처리하지 않음")
        # A contract.MissionState.handoff
        if mission_id != self.mission_id:
            return "rejected"
        if event_id in self.handoff_results:
            original_step, outcome = self.handoff_results[event_id]
            return outcome if original_step == step_id else "conflict"
        if self.hold_id or (self.auto_dispatch and (not self.ready or not self.run_authorized)):
            return "rejected"
        # A node.handoff: 두 칸 모드에서는 센서 조건(handoff_ready)이 맞아야 대상 칸이 확인된 것으로 본다
        verified = None
        if self.bag_sensors:
            b = self.bag_slots()
            verified = b["target_slot"] if b["handoff_ready"] else None
        completed_now = (not self.bag_sensors or (verified is not None and step_id == self.current)) \
            and self._confirm(mission_id, step_id)
        if completed_now and verified:
            job = self.steps[step_id]["job_id"]
            self.slot_jobs[verified - 1] = job if self.steps[step_id]["kind"] == PICKUP else None
        outcome = "accepted" if completed_now else "rejected"
        self.handoff_results[event_id] = (step_id, outcome)
        # A node.handoff: 인계가 끝나면 보류된 계획을 적용
        if completed_now and self.candidate is not None:
            self._apply(self.candidate)
        if completed_now and self.auto_dispatch and self.mission_status == "completed":
            self.run_authorized = False
        return outcome

    # ---------------------------------------------------------------- 가상 적재함 (A PR #32 node.slot_status 규칙)
    def target_slot(self):
        """A contract.target_slot: 현재 단계가 있으면(이동 중 포함) 적재는 첫 빈 칸, 하역은 그 주문이 든 칸."""
        if not self.bag_sensors or not self.current:
            return None
        step = self.steps[self.current]
        key = None if step["kind"] == PICKUP else step["job_id"]
        return self.slot_jobs.index(key) + 1 if key in self.slot_jobs else None

    def bag_slots(self):
        before = [j is not None for j in self.slot_jobs]
        target = self.target_slot()
        after = before.copy()
        if target:
            after[target - 1] = not after[target - 1]
        beams = list(self.occupied)
        # 대기 중에는 대상 칸만 바뀔 수 있다. 이동 중 바뀐 칸은 되돌려야 인계가 수락된다.
        wrong = any(seen is not None and seen != before[i] and not (self.waiting and i + 1 == target)
                    for i, seen in enumerate(beams))
        ready = (self.waiting and not self.recovery_required and target is not None and not wrong
                 and not self.slot_alarm and beams == after)
        return {"jobs": list(self.slot_jobs), "occupied": beams, "target_slot": target,
                "alarm": self.slot_alarm or wrong, "handoff_ready": ready,
                "dispatch_ready": not self.slot_alarm and not wrong and beams == before}

    def payload_ready(self):
        return not self.bag_sensors or self.bag_slots()["dispatch_ready"]

    def set_sensor(self, slot: int, value: bool | None):
        self.occupied[slot - 1] = value
        self._observe()
        self._track_unloading()

    def _observe(self):
        """A node.observe_slots 와 같은 규칙: 두 칸이 배정과 같으면 경보 해제, 이동 중(대기 아님)에 다르면 경보를 건다."""
        expected = [j is not None for j in self.slot_jobs]
        if self.occupied == expected:
            self.slot_alarm = False
        elif not self.waiting and any(o is not None and o != e for o, e in zip(self.occupied, expected)):
            self.slot_alarm = True

    def _track_unloading(self):
        """MOCK beams hold their value until changed, including between UI polls."""
        if not (self.bag_sensors and self.waiting and self.ready and self.run_authorized
                and not self.recovery_required and self._attempt_id
                and self.steps[self.current]["kind"] == DROPOFF and self.target_slot()
                and self.bag_slots()["dispatch_ready"]):
            self._occupied_since = None
            return None
        now = self._alert_clock()
        if self._occupied_since is None or now < self._occupied_since:
            self._occupied_since = now
        elapsed = int(now - self._occupied_since)
        if elapsed < 30:
            return None
        level = "control" if elapsed >= 60 else "staff"
        if level not in self._alert_ids:
            self._alert_ids[level] = uuid4().hex
        return {"alert_id": self._alert_ids[level], "level": level, "elapsed_sec": elapsed,
                "mission_id": self.mission_id, "step_id": self.current, "attempt_id": self._attempt_id,
                "waypoint_id": self.steps[self.current]["waypoint_id"], "target_slot": self.target_slot()}

    def _auto_sensor(self):
        """직원이 대상 칸에 넣거나 꺼낸 것처럼 (도착 1.5초 뒤, 배속 무관)."""
        if not (self.sensor_auto and self.waiting and self._arrived_at):
            return
        if time.monotonic() - self._arrived_at < 1.5:
            return
        t = self.target_slot()
        if t and self.occupied[t - 1] is not None:
            self.occupied[t - 1] = self.steps[self.current]["kind"] == PICKUP
            self._observe()
        self._arrived_at = None

    # ---------------------------------------------------------------- 상태 (A → E)
    def _snapshot(self):
        alert = self._track_unloading()
        steps = [{**s, "status": self.step_status(sid)} for sid, s in self.steps.items()]
        job_ids = list(dict.fromkeys(s["job_id"] for s in self.steps.values()))
        robot = {**self.robot, "at": self.at_wp, "moving_to": self.move["to"] if self.move and not self.hold_id else None}
        if self.move:  # 관제 지도에서만 쓰는 구간 정보. 원래 MOCK 좌표와 운행 시간은 그대로 둔다.
            robot["mock_leg"] = {"start": dict(self.move["from"]), "progress": self.move.get("progress", 0.0)}
        return {
            "source": "MOCK",
            "mission_id": self.mission_id,
            "mission_status": self.mission_status,
            "plan_status": self.plan_status,
            "active_version": self.active_version,
            "cost_revision": self.cost_revision,
            "recovery_required": self.recovery_required,
            "auto_dispatch": self.auto_dispatch,
            "control_hold": ({"hold_id": self.hold_id, "confirmed": True,
                              "can_release": self._may_release()} if self.hold_id else None),
            "run_authorized": self.run_authorized,
            "ready": self.ready,
            "current_goal": self.current_goal(),
            "waiting_confirmation": self.waiting,
            "order": list(self.order),
            "deferred_order": list(self.candidate) if self.candidate is not None else None,
            "steps": steps,
            "jobs": [{"job_id": j, "status": self.job_status(j)} for j in job_ids],
            "robot": robot,
            **({"bag_slots": dict(self.bag_slots(), observed_after_arrival=self.waiting)}
               if self.bag_sensors else {}),
            **({"unloading_alert": alert} if alert else {}),
        }

    # ---------------------------------------------------------------- 주행 흉내 (auto_run)
    def _xy(self, wp):
        w = self.wps[wp]
        return {"x": w["x"], "y": w["y"]}

    def _begin_move(self, to):
        a, b = self.robot, self._xy(to)
        dur = math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / ROBOT_SPEED / self.scale
        self.move = {"from": dict(a), "to": to, "t0": time.monotonic(), "dur": max(dur, 0.3)}
        self.at_wp = None

    def tick(self):
        self._start_if_ready()
        if self.auto_dispatch:
            if self.hold_id or not self.run_authorized:
                return
            if not self.ready or self.recovery_required or (not self.waiting and not self.payload_ready()):
                self.hold_id = uuid4().hex
                self.run_authorized = False
                return
        if self.move:
            m = self.move
            k = min(1.0, (time.monotonic() - m["t0"]) / m["dur"])
            m["progress"] = k
            b = self._xy(m["to"])
            self.robot = {"x": m["from"]["x"] + (b["x"] - m["from"]["x"]) * k,
                          "y": m["from"]["y"] + (b["y"] - m["from"]["y"]) * k}
            if k < 1.0:
                return
            self.move, self.at_wp = None, m["to"]
            goal = self.current_goal()
            if goal and goal["waypoint_id"] == m["to"]:
                if goal["step_id"]:
                    self.arrive(goal["step_id"])
                else:
                    self.arrive_home()
            return
        if self.waiting:
            self._auto_sensor()
            return
        goal = self.current_goal() or self.claim_next_goal()
        if goal:
            if self.at_wp == goal["waypoint_id"]:     # 이미 그 지점에 있음 → 바로 도착 처리
                self.arrive(goal["step_id"]) if goal["step_id"] else self.arrive_home()
            else:
                self._begin_move(goal["waypoint_id"])

    async def _loop(self):
        while True:
            self.tick()
            await asyncio.sleep(0.1)
