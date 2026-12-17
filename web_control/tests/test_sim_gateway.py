"""SIM: E → A HTTP/JSON 게이트웨이 연결 (PR #25 WEB_SIM.md).

FakeGateway 는 A `mission_web_gateway` 의 HTTP 주문·인계 응답 규칙을 모사한다.
  - mission_id 가 다르거나 기존 job_id의 지점이 달라지면 409 conflict, 잘못된 입력은 422
  - 같은 주문·같은 인계를 다시 보내면 같은 응답
  - 도착 전 인계는 rejected, 같은 event_id 를 다른 단계에 쓰면 conflict
  - 복구 중 새 요청은 409 recovery_pending, 저장 예외는 503 unconfirmed
실제 A·C·D 통합 검증 기록은 WEB_SIM.md에서 관리한다.
"""
import asyncio

import httpx
import pytest
from fastapi.testclient import TestClient

from app.db import Database
from app.http_mission import HttpMissionClient
from app.main import BASE_DIR, create_app, waypoint_config
from app.requests_service import RequestService

AIRPORT = BASE_DIR.parent / "experiments" / "airport_sim" / "assets" / "waypoints.yaml"   # 공용 원본


class FakeGateway:
    def __init__(self, mission_id="MISSION-SIM-1"):
        self.mission_id = mission_id
        self.waypoints = set(waypoint_config(AIRPORT)["pickups"] + waypoint_config(AIRPORT)["dropoffs"] + ["HOME"])
        self.orders = {}             # job_id → (pickup, dropoff)
        self.authorized = False
        self.status = {}             # step_id → pending/executing/waiting_confirmation/completed
        self.goal = None             # {"step_id", "waypoint_id"} — HOME 복귀는 step_id None
        self.completed = False
        self.events = {}             # event_id → (step_id, outcome)
        self.accepted = []           # 수락된 인계 (A 원장 기록 대신)
        self.requests = []           # 받은 (method, path, body)
        self.recovery = False
        self.drop_next = False       # 처리한 뒤 응답 유실
        self.fail_next = False       # 503 unconfirmed (처리 안 함)

    # ----------------------------------------------------------- 로봇 진행 (A·C·D·Nav2 대신)
    def steps(self):
        for job, (pickup, dropoff) in self.orders.items():
            yield job, f"{job}-PICKUP", "PICKUP", pickup
            yield job, f"{job}-DROPOFF", "DROPOFF", dropoff

    def arrive(self):
        """다음 목표로 출발해 도착 → 인계 대기. 인계가 끝나기 전에는 다음 목표를 내지 않는다."""
        assert self.authorized and not self.completed
        assert self.goal is None, "이전 단계 인계 전에는 다음 목표가 없어야 함"
        for _, sid, _, wp in self.steps():
            if self.status[sid] == "pending":
                self.goal = {"step_id": sid, "waypoint_id": wp}
                self.status[sid] = "waiting_confirmation"
                return sid
        raise AssertionError("남은 단계 없음")

    def home(self):
        self.goal = {"step_id": None, "waypoint_id": "HOME"}

    def arrive_home(self):
        self.goal, self.completed, self.authorized = None, True, False

    # ----------------------------------------------------------- HTTP
    def restart_a(self):
        """같은 DB로 A 재시작: 진행 중이던 목표가 있으면 복구 확인, 실행 승인 해제 (PR #25 advance)."""
        self.recovery, self.authorized = True, False

    def d_confirms(self):
        """D가 기존 목표 도착을 확인 → 복구 해제. 인계 대기는 그대로, 실행은 다시 승인해야 함."""
        self.recovery = False

    def state(self):
        steps = [{"job_id": job, "step_id": sid, "kind": kind, "waypoint_id": wp,
                  "prerequisite_ids": [] if kind == "PICKUP" else [f"{job}-PICKUP"],
                  "status": self.status[sid]} for job, sid, kind, wp in self.steps()]
        waiting = bool(self.goal and self.goal["step_id"] and self.status[self.goal["step_id"]] == "waiting_confirmation")
        return {"source": "SIM", "mission_id": self.mission_id,
                "mission_status": "completed" if self.completed else ("returning_home" if self.goal and not self.goal["step_id"] else "active"),
                "plan_status": "applied" if self.orders else "idle", "cost_revision": getattr(self, "rev", "nav2-v1-test"),
                "active_version": 1 if self.orders else 0, "recovery_required": self.recovery,
                "run_authorized": self.authorized and not self.completed and not self.recovery, "ready": True,
                "current_goal": dict(self.goal, mission_id=self.mission_id, plan_version=1, attempt_id=None) if self.goal else None,
                "waiting_confirmation": waiting and not self.recovery, "steps": steps,
                "order": [s["step_id"] for s in steps if s["status"] == "pending"],
                "jobs": [{"job_id": job, "status": "completed" if self.completed else "active"} for job in self.orders]}

    def handle(self, request: httpx.Request) -> httpx.Response:
        import json
        body = json.loads(request.content) if request.content else None
        self.requests.append((request.method, request.url.path, body))
        if request.method == "GET" and request.url.path == "/v1/state":
            return httpx.Response(200, json=self.state())
        if self.fail_next:
            self.fail_next = False
            return httpx.Response(503, json={"error": "unconfirmed"})
        fields = {"/v1/jobs": {"mission_id", "job_id", "pickup", "dropoff"}, "/v1/run": {"mission_id"},
                  "/v1/handoffs": {"mission_id", "step_id", "event_id"}}[request.url.path]
        if not isinstance(body, dict) or set(body) != fields or not all(isinstance(v, str) and v.strip() for v in body.values()):
            return httpx.Response(422, json={"error": "invalid_input", "reason": "required string fields: " + ", ".join(sorted(fields))})
        if body["mission_id"] != self.mission_id:
            return httpx.Response(409, json={"error": "conflict", "reason": "mission_id differs from the active mission"})
        if request.url.path == "/v1/jobs":
            res = self._jobs(body)
        elif request.url.path == "/v1/run":
            res = self._run()
        else:
            res = self._handoff(body)
        if self.drop_next:
            self.drop_next = False
            raise httpx.ReadTimeout("응답 유실 (A는 이미 처리함)", request=request)
        return res

    def _jobs(self, b):
        if b["pickup"] == b["dropoff"] or not {b["pickup"], b["dropoff"]} <= self.waypoints:
            return httpx.Response(422, json={"error": "invalid_input", "reason": "choose two distinct waypoints"})
        job = b["job_id"]
        route = (b["pickup"], b["dropoff"])
        if job in self.orders:
            if self.orders[job] != route:
                return httpx.Response(409, json={"error": "conflict", "reason": "job_id already registered with different waypoints"})
        elif self.recovery:
            return httpx.Response(409, json={"error": "recovery_pending"})
        elif self.completed or (self.goal and self.goal["step_id"] is None):
            return httpx.Response(409, json={"error": "conflict", "reason": "mission is returning home or complete"})
        else:
            self.orders[job] = route
            self.status.update({f"{job}-PICKUP": "pending", f"{job}-DROPOFF": "pending"})
        return httpx.Response(200, json={"outcome": "accepted", "mission_id": self.mission_id, "job_id": b["job_id"]})

    def _run(self):
        if self.recovery:
            return httpx.Response(409, json={"error": "recovery_pending", "reason": "external step reconciliation required"})
        if self.completed or not self.orders:
            return httpx.Response(200, json={"outcome": "rejected", "reason": "mission is complete or empty"})
        if self.authorized:
            return httpx.Response(200, json={"outcome": "accepted", "reason": "already authorized"})
        self.authorized = True
        return httpx.Response(200, json={"outcome": "accepted", "reason": ""})

    def _handoff(self, b):
        eid, sid = b["event_id"], b["step_id"]
        if eid in self.events:   # 이미 처리한 인계: 복구 중에도 기존 결과
            first_step, outcome = self.events[eid]
            return httpx.Response(200, json={"outcome": outcome if first_step == sid else "conflict"})
        if self.recovery:
            return httpx.Response(409, json={"error": "recovery_pending", "reason": "external step reconciliation required"})
        if self.goal and self.goal["step_id"] == sid and self.status.get(sid) == "waiting_confirmation":
            self.status[sid], self.goal = "completed", None
            self.accepted.append(eid)
            outcome = "accepted"
        else:
            outcome = "rejected"   # 도착 전 인계 등
        self.events[eid] = (sid, outcome)
        return httpx.Response(200, json={"outcome": outcome})


@pytest.fixture
def gw():
    return FakeGateway()


@pytest.fixture
def sim(db_path, gw):
    client = HttpMissionClient("http://a-gateway", transport=httpx.MockTransport(gw.handle))
    with TestClient(create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False,
                               waypoints_file=AIRPORT)) as http:
        yield http


def posts(gw, path):
    return [b for m, p, b in gw.requests if m == "POST" and p == path]


def order_and_run(sim, gw):
    r = sim.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"})
    assert r.status_code == 201 and r.json()["status"] == "ACCEPTED", r.text
    r = sim.post("/api/mission/run", json={"mission_id": gw.mission_id})
    assert r.status_code == 200 and r.json()["outcome"] == "accepted", r.text
    return r


# ----------------------------------------------------------------- 설정
def test_sim_config_offers_airport_pickups_and_gates(sim):
    c = sim.get("/api/config").json()
    assert c["run_mode"] == "SIM"
    assert c["pickups"] == ["S1", "S2", "S3", "S4"]
    assert c["dropoffs"] == [f"G{i}" for i in range(1, 9)]
    wp = {w["id"]: w for w in c["waypoints"]}
    assert (wp["S4"]["x"], wp["S4"]["y"]) == (6.4, -0.1) and (wp["G8"]["x"], wp["G8"]["y"]) == (12.0, -2.0)
    assert c["cost_revision"] is None and c["start_waypoint"] is None   # A가 정한다


def test_sim_rejects_gate_as_pickup_before_calling_a(sim, gw):
    r = sim.post("/api/job-requests", json={"pickup": "G8", "dropoff": "S4"})
    assert r.status_code == 422
    assert posts(gw, "/v1/jobs") == []


# ----------------------------------------------------------------- 완료 기준 (WEB_SIM.md)
@pytest.mark.parametrize("observation", ["recovering", "another_mission", "offline", "missing_flag", "null_flag"])
def test_restart_preserves_held_order_and_handoff_until_same_mission_is_clear(db_path, gw, observation):
    def open_web(handler):
        client = HttpMissionClient("http://a", transport=httpx.MockTransport(handler))
        return TestClient(create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False))

    with open_web(gw.handle) as http:
        order_and_run(http, gw)
        job = next(iter(gw.orders))
        gw.arrive()
        gw.restart_a()
        # Submit the handoff first so both calls reach A and record its recovery response.
        pending_handoff = http.post("/api/handoffs", json={
            "mission_id": gw.mission_id, "step_id": job + "-PICKUP",
        }).json()
        pending_job = http.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G5"}).json()
        assert pending_job["status"] == pending_handoff["status"] == "RECOVERY_PENDING"

    def observe(request):
        if request.url.path == "/v1/state":
            if observation == "offline":
                raise httpx.ConnectError("offline", request=request)
            state = gw.state()
            if observation == "another_mission":
                state.update(mission_id="other", recovery_required=False)
            elif observation == "missing_flag":
                del state["recovery_required"]
            elif observation == "null_flag":
                state["recovery_required"] = None
            return httpx.Response(200, json=state)
        return gw.handle(request)

    job_posts, handoff_posts = list(posts(gw, "/v1/jobs")), list(posts(gw, "/v1/handoffs"))
    with open_web(observe) as http:
        assert http.get("/api/recovery").json() == {"job_requests": 0, "handoffs": 0}
        svc = http.app.state.svc
        state = http.get("/api/state").json()
        if state["a_connected"]:
            assert asyncio.run(svc.sync_with_a(state["a_state"], min_interval=0)) == 0
        assert svc.get_job_request(pending_job["request_id"])["status"] == "RECOVERY_PENDING"
        assert svc.get_handoff(pending_handoff["event_id"])["status"] == "RECOVERY_PENDING"
        for path, key in [("job-requests", pending_job["request_id"]), ("handoffs", pending_handoff["event_id"])]:
            held = http.post(f"/api/{path}/{key}/retry").json()
            assert (held["status"], held["attempts"]) == ("RECOVERY_PENDING", 1)
        assert posts(gw, "/v1/jobs") == job_posts and posts(gw, "/v1/handoffs") == handoff_posts
        gw.d_confirms()
        assert asyncio.run(svc.sync_with_a(gw.state(), min_interval=0)) == 2
        assert posts(gw, "/v1/jobs")[-1] == job_posts[-1]
        assert posts(gw, "/v1/handoffs")[-1] == handoff_posts[-1]
        assert svc.get_job_request(pending_job["request_id"])["status"] == "ACCEPTED"
        assert svc.get_handoff(pending_handoff["event_id"])["status"] == "ACCEPTED"


@pytest.mark.parametrize("restart", [False, True])
@pytest.mark.parametrize("older", ["job", "handoff", "tie"])
def test_replay_uses_recorded_order_across_orders_and_handoffs(db_path, gw, restart, older):
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    with TestClient(create_app(db_path, client, "SIM", False)) as http:
        order_and_run(http, gw)
        sid = gw.arrive()
        gw.restart_a()
        event = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": sid}).json()
        job = http.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G5"}).json()
        db = http.app.state.db
        db.execute("UPDATE job_requests SET created_at=? WHERE request_id=?",
                   ("02" if older == "handoff" else "01", job["request_id"]))
        db.execute("UPDATE handoff_events SET created_at=? WHERE event_id=?",
                   ("02" if older == "job" else "01", event["event_id"]))
        gw.d_confirms()
        begin = len(gw.requests)
        later = (f"/api/job-requests/{job['request_id']}/retry" if older == "handoff"
                 else f"/api/handoffs/{event['event_id']}/retry")
        assert http.post(later).json()["attempts"] == 1
        if restart:
            asyncio.run(http.app.state.svc.recover())
        else:
            asyncio.run(http.app.state.svc.sync_with_a(gw.state()))
        sent = [path for method, path, _ in gw.requests[begin:] if method == "POST"]
        assert sent == (["/v1/handoffs", "/v1/jobs"] if older == "handoff" else ["/v1/jobs", "/v1/handoffs"])


def test_unconfirmed_older_order_holds_later_handoff_until_next_sync(db_path, gw):
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    with TestClient(create_app(db_path, client, "SIM", False)) as http:
        order_and_run(http, gw)
        sid = gw.arrive()
        gw.restart_a()
        job = http.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G5"}).json()
        event = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": sid}).json()
        gw.d_confirms()
        svc = http.app.state.svc
        gw.fail_next = True  # A returns 503 before applying the oldest request.
        assert asyncio.run(svc.sync_with_a(gw.state())) == 1
        assert svc.get_job_request(job["request_id"])["status"] == "UNCONFIRMED"
        assert svc.get_handoff(event["event_id"])["attempts"] == 0
        assert asyncio.run(svc.sync_with_a(gw.state(), min_interval=60)) == 0
        assert asyncio.run(svc.sync_with_a(gw.state(), min_interval=0)) == 2
        assert svc.get_handoff(event["event_id"])["status"] == "ACCEPTED"


@pytest.mark.parametrize("previously_sent", [False, True])
def test_order_awaiting_mission_identity_precedes_held_handoff(db_path, gw, previously_sent):
    state_offline = False

    def handle(request):
        if state_offline and request.url.path == "/v1/state":
            raise httpx.ConnectError("state unavailable", request=request)
        return gw.handle(request)

    client = HttpMissionClient("http://a", transport=httpx.MockTransport(handle))
    with TestClient(create_app(db_path, client, "SIM", False)) as http:
        order_and_run(http, gw)
        sid = gw.arrive()
        gw.restart_a()
        state_offline = True
        job = http.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G5"}).json()
        assert job["mission_id"] is None and job["status"] == "UNCONFIRMED"
        event = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": sid}).json()
        assert event["status"] == "UNCONFIRMED" and event["attempts"] == 0
        if previously_sent:
            # Older E versions could send the handoff and get a recovery hold before binding the order.
            http.app.state.db.execute("UPDATE handoff_events SET status='RECOVERY_PENDING', attempts=1 "
                                      "WHERE event_id=?", (event["event_id"],))
        gw.d_confirms()
        svc = http.app.state.svc
        assert asyncio.run(svc.sync_with_a(gw.state(), min_interval=0)) == 1
        assert svc.get_handoff(event["event_id"])["attempts"] == int(previously_sent)
        state_offline = False
        assert asyncio.run(svc.sync_with_a(gw.state(), min_interval=0)) == 2
        assert svc.get_job_request(job["request_id"])["mission_id"] == gw.mission_id
        assert svc.get_handoff(event["event_id"])["status"] == "ACCEPTED"


def test_interrupted_handoff_remains_retryable_after_older_order_times_out(db_path, gw):
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    with TestClient(create_app(db_path, client, "SIM", False)) as http:
        order_and_run(http, gw)
        sid = gw.arrive()
        gw.restart_a()
        job = http.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G5"}).json()
        event = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": sid}).json()
        # Recreate E's on-disk state when killed between insertion and the first POST.
        http.app.state.db.execute("UPDATE handoff_events SET status='PENDING_SEND', attempts=0 WHERE event_id=?",
                                  (event["event_id"],))
        gw.d_confirms()
        gw.fail_next = True
        svc = http.app.state.svc
        assert asyncio.run(svc.recover()) == {"job_requests": 1, "handoffs": 0}
        assert svc.get_handoff(event["event_id"])["attempts"] == 0
        assert asyncio.run(svc.sync_with_a(gw.state())) == 2
        assert svc.get_job_request(job["request_id"])["status"] == "ACCEPTED"
        assert svc.get_handoff(event["event_id"])["status"] == "ACCEPTED"


def test_one_order_s4_to_g8_load_unload_and_home(sim, gw):
    order_and_run(sim, gw)
    job_body = posts(gw, "/v1/jobs")[0]
    assert job_body == {"mission_id": gw.mission_id, "job_id": job_body["job_id"], "pickup": "S4", "dropoff": "G8"}
    rec = sim.get("/api/job-requests").json()[0]
    assert rec["mission_id"] == gw.mission_id and rec["job_id"] == job_body["job_id"]

    step = gw.arrive()                                     # S4 도착 → 적재 대기
    a = sim.get("/api/state").json()["a_state"]
    assert step.endswith("-PICKUP") and a["waiting_confirmation"] and a["current_goal"]["step_id"] == step
    r = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step})
    assert r.status_code == 201 and r.json()["status"] == "ACCEPTED"

    step = gw.arrive()                                     # G8 도착 → 하역 대기
    assert step.endswith("-DROPOFF")
    r = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step})
    assert r.json()["status"] == "ACCEPTED"

    gw.home()
    a = sim.get("/api/state").json()["a_state"]
    assert a["current_goal"]["step_id"] is None and a["mission_status"] == "returning_home"
    gw.arrive_home()
    assert sim.get("/api/state").json()["a_state"]["mission_status"] == "completed"
    assert len(gw.accepted) == 2
    for b in posts(gw, "/v1/handoffs"):
        assert set(b) == {"mission_id", "step_id", "event_id"}


def test_handoff_before_arrival_is_rejected_by_a(sim, gw):
    order_and_run(sim, gw)
    job = posts(gw, "/v1/jobs")[0]["job_id"]
    r = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": f"{job}-PICKUP"})
    assert r.json()["status"] == "REJECTED" and gw.accepted == []


# ----------------------------------------------------------------- 재전송
def test_lost_handoff_response_is_resent_with_same_ids(sim, gw):
    order_and_run(sim, gw)
    step = gw.arrive()
    gw.drop_next = True
    r = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step})
    h = r.json()
    assert h["status"] == "UNCONFIRMED"
    r = sim.post(f"/api/handoffs/{h['event_id']}/retry")
    assert r.json()["status"] == "ACCEPTED"
    sent = posts(gw, "/v1/handoffs")
    assert len(sent) == 2 and sent[0] == sent[1] == {"mission_id": gw.mission_id, "step_id": step, "event_id": h["event_id"]}
    assert gw.accepted == [h["event_id"]]                 # A 원장에는 한 번만


def test_lost_job_response_is_resent_with_same_mission_and_job(sim, gw):
    gw.drop_next = True
    r = sim.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"})
    rec = r.json()
    assert rec["status"] == "UNCONFIRMED" and rec["mission_id"] == gw.mission_id
    r = sim.post(f"/api/job-requests/{rec['request_id']}/retry")
    assert r.json()["status"] == "ACCEPTED"
    sent = posts(gw, "/v1/jobs")
    assert len(sent) == 2 and sent[0] == sent[1]   # 같은 mission_id·job_id·지점으로 재전송
    assert sim.get("/api/job-requests").json()[0]["job_id"] == sent[0]["job_id"]


def test_resend_uses_stored_mission_id_not_a_new_one(sim, gw):
    """mission_id 는 처음 보내기 전에 읽어 저장하고, 재전송에는 그 값을 쓴다 (다시 읽지 않음)."""
    gw.drop_next = True
    rec = sim.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"}).json()
    first = rec["mission_id"]
    gw.mission_id = "MISSION-SIM-2"           # A가 새 미션으로 바뀐 경우
    rec = sim.post(f"/api/job-requests/{rec['request_id']}/retry").json()
    assert posts(gw, "/v1/jobs")[-1]["mission_id"] == first
    assert rec["status"] == "CONFLICT"        # A가 409 conflict → E가 추측해 새 미션에 넣지 않음


@pytest.mark.parametrize("first_unconfirmed", [False, True], ids=["final", "unconfirmed"])
def test_concurrent_job_retry_cannot_change_mission(db_path, gw, first_unconfirmed):
    async def scenario():
        original_mission = gw.mission_id
        first_lookup = asyncio.Event()
        retry_lookup = asyncio.Event()
        release_first = asyncio.Event()
        release_retry = asyncio.Event()

        async def handle(request):
            response = gw.handle(request)
            if request.url.path == "/v1/state":
                if response.json()["mission_id"] == original_mission:
                    first_lookup.set()
                    await release_first.wait()
                else:
                    retry_lookup.set()
                    await release_retry.wait()
            return response

        db = Database(db_path)
        client = HttpMissionClient("http://a-gateway", transport=httpx.MockTransport(handle))
        try:
            service = RequestService(db, client)
            async with asyncio.TaskGroup() as tasks:
                initial = tasks.create_task(service.request_job("S4", "G8"))
                await first_lookup.wait()
                request_id = service.list_job_requests(1)[0]["request_id"]
                gw.mission_id = "MISSION-SIM-2"
                retry = tasks.create_task(service.retry_job(request_id))
                await retry_lookup.wait()

                gw.fail_next = first_unconfirmed
                release_first.set()
                first = await initial
                assert first["status"] == ("UNCONFIRMED" if first_unconfirmed else "CONFLICT")
                release_retry.set()

            assert not gw.orders, "the old order was accepted into the new mission"
            sent = posts(gw, "/v1/jobs")
            assert len(sent) == (2 if first_unconfirmed else 1)
            assert all(body["mission_id"] == original_mission and body["job_id"] == first["job_id"] for body in sent)
            assert retry.result()["mission_id"] == original_mission
            assert retry.result()["status"] == "CONFLICT"
        finally:
            await client.stop()
            db.close()

    asyncio.run(asyncio.wait_for(scenario(), timeout=5))


@pytest.mark.parametrize("fault", ["truncated", "missing_outcome", "wrong_mission", "wrong_job", "unknown_409"])
def test_invalid_job_receipt_stays_open_until_matching_ack(db_path, gw, fault):
    def reply(request):
        response = gw.handle(request)
        if request.url.path == "/v1/jobs" and len(posts(gw, "/v1/jobs")) == 1:
            receipt = response.json()
            if fault == "unknown_409":
                return httpx.Response(409, json=["unknown"])
            if fault == "truncated":
                return httpx.Response(200, content=b'{"outcome":')
            if fault == "missing_outcome":
                del receipt["outcome"]
            elif fault == "wrong_mission":
                receipt["mission_id"] = "another-mission"
            else:
                receipt["job_id"] = "another-job"
            return httpx.Response(200, json=receipt)
        return response

    client = HttpMissionClient("http://a", transport=httpx.MockTransport(reply))
    with TestClient(create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False)) as http:
        first = http.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"}).json()
        assert first["status"] == "UNCONFIRMED"
        assert len(gw.orders) == 1
        service = http.app.state.svc
        assert asyncio.run(service.sync_with_a(gw.state(), min_interval=0)) == 1
        sent = posts(gw, "/v1/jobs")
        assert len(sent) == 2 and sent[0] == sent[1]
        assert len(gw.orders) == 1
        assert service.get_job_request(first["request_id"])["status"] == "ACCEPTED"


def test_malformed_state_and_run_reply_remain_unconfirmed(db_path):
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(
        lambda request: httpx.Response(200, json={})))
    with TestClient(create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False)) as http:
        assert not http.get("/api/state").json()["a_connected"]
        assert http.post("/api/mission/run", json={"mission_id": "M"}).status_code == 504


def test_invalid_handoff_receipt_reconciles_with_original_event(db_path, gw):
    def reply(request):
        response = gw.handle(request)
        if request.url.path == "/v1/handoffs" and len(posts(gw, "/v1/handoffs")) == 1:
            return httpx.Response(200, json={"outcome": ["accepted"]})
        return response

    client = HttpMissionClient(transport=httpx.MockTransport(reply))
    with TestClient(create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False)) as http:
        order_and_run(http, gw)
        step = gw.arrive()
        event = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
        assert event["status"] == "UNCONFIRMED"
        assert gw.accepted == [event["event_id"]]
        service = http.app.state.svc
        assert asyncio.run(service.sync_with_a(gw.state(), min_interval=0)) == 1
        sent = posts(gw, "/v1/handoffs")
        assert len(sent) == 2 and sent[0] == sent[1]
        assert gw.accepted == [event["event_id"]]
        assert service.get_handoff(event["event_id"])["status"] == "ACCEPTED"


def test_503_unconfirmed_is_not_failure(sim, gw):
    order_and_run(sim, gw)
    step = gw.arrive()
    gw.fail_next = True
    h = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert h["status"] == "UNCONFIRMED" and "503" in h["last_error"]
    assert sim.post(f"/api/handoffs/{h['event_id']}/retry").json()["status"] == "ACCEPTED"


def test_recovery_pending_then_resend_after_recovery(sim, gw):
    order_and_run(sim, gw)
    step = gw.arrive()
    gw.recovery = True
    h = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert h["status"] == "RECOVERY_PENDING"
    gw.recovery = False
    assert sim.post(f"/api/handoffs/{h['event_id']}/retry").json()["status"] == "ACCEPTED"


def test_run_during_recovery_is_503_to_browser(sim, gw):
    sim.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"})
    gw.recovery = True
    r = sim.post("/api/mission/run", json={"mission_id": gw.mission_id})
    assert r.status_code == 503


# ----------------------------------------------------------------- 충돌·입력 오류
def test_two_orders_and_reuse_of_a_job_id(sim, gw):
    order_and_run(sim, gw)
    first_step = gw.arrive()
    second = sim.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G5"}).json()
    assert second["status"] == "ACCEPTED"
    original = posts(gw, "/v1/jobs")[-1]
    for body, expected in [(original, 200), (dict(original, dropoff="G8"), 409)]:
        response = gw.handle(httpx.Request("POST", "http://a/v1/jobs", json=body))
        assert response.status_code == expected
    assert len(gw.state()["steps"]) == 4 and gw.goal["step_id"] == first_step


def test_browser_replay_and_new_order_on_same_route(sim, gw):
    body = {"pickup": "S4", "dropoff": "G8", "intent_id": "a" * 32}
    first = sim.post("/api/job-requests", json=body).json()
    replay = sim.post("/api/job-requests", json=body).json()
    assert replay == first
    assert sim.post("/api/job-requests", json=dict(body, dropoff="G5")).status_code == 409
    assert len(posts(gw, "/v1/jobs")) == 1
    other = sim.post("/api/job-requests", json=dict(body, intent_id="b" * 32)).json()
    assert other["status"] == "ACCEPTED" and other["job_id"] != first["job_id"]
    assert len(gw.state()["steps"]) == 4


def test_same_browser_intent_during_first_send_and_after_restart(db_path, gw):
    async def scenario():
        started, release = asyncio.Event(), asyncio.Event()

        async def delayed(request):
            response = gw.handle(request)
            if request.url.path == "/v1/jobs":
                started.set()
                await release.wait()
            return response

        client = HttpMissionClient("http://a", transport=httpx.MockTransport(delayed))
        db = Database(db_path)
        intent = "c" * 32
        try:
            svc = RequestService(db, client)
            async with asyncio.TaskGroup() as group:
                first = group.create_task(svc.request_job("S4", "G8", intent_id=intent))
                await started.wait()
                duplicate = await svc.request_job("S4", "G8", intent_id=intent)
                assert duplicate["status"] == "PENDING_SEND"
                release.set()
            accepted = first.result()
            assert accepted["status"] == "ACCEPTED" and duplicate["job_id"] == accepted["job_id"]
            db.close()
            db = Database(db_path)
            reopened = RequestService(db, client)
            assert await reopened.request_job("S4", "G8", intent_id=intent) == accepted
            assert len(posts(gw, "/v1/jobs")) == 1
        finally:
            await client.stop()
            db.close()

    asyncio.run(asyncio.wait_for(scenario(), timeout=5))


def test_job_sync_only_after_same_mission_recovers(sim, gw):
    order_and_run(sim, gw)
    gw.arrive()
    gw.restart_a()
    row = sim.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G5"}).json()
    assert row["status"] == "RECOVERY_PENDING"
    sync = sim.app.state.svc.sync_with_a
    assert asyncio.run(sync(gw.state(), min_interval=0)) == 0
    gw.d_confirms()
    assert asyncio.run(sync(dict(gw.state(), mission_id="other"), min_interval=0)) == 0
    assert asyncio.run(sync(gw.state(), min_interval=0)) == 1
    assert posts(gw, "/v1/jobs")[-2] == posts(gw, "/v1/jobs")[-1]
    assert sim.app.state.svc.get_job_request(row["request_id"])["status"] == "ACCEPTED"
    assert asyncio.run(sync(gw.state(), min_interval=0)) == 0
    assert len(gw.state()["steps"]) == 4 and not gw.authorized


def test_stale_mission_id_on_run_is_409(sim, gw):
    sim.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"})
    r = sim.post("/api/mission/run", json={"mission_id": "MISSION-OLD"})
    assert r.status_code == 409


def test_duplicate_wording_is_not_treated_as_accepted():
    """계약: '중복'이라는 문구만으로 접수를 성공 처리하지 않는다."""
    import asyncio
    from app.db import Database
    from app.requests_service import RequestService

    calls = []

    def reply(request):
        if request.url.path == "/v1/state":
            return httpx.Response(200, json={"mission_id": "M"})
        calls.append(request.url.path)
        if len(calls) == 1:
            raise httpx.ReadTimeout("응답 유실", request=request)
        return httpx.Response(422, json={"error": "invalid_input", "reason": "duplicate job or step"})

    async def scenario():
        client = HttpMissionClient("http://a", transport=httpx.MockTransport(reply))
        svc = RequestService(Database(":memory:"), client)
        first = await svc.request_job("S4", "G8")
        again = await svc.retry_job(first["request_id"])   # 재전송(시도 2회째)에서 'duplicate' 응답
        return first, again

    first, again = asyncio.run(scenario())
    assert first["status"] == "UNCONFIRMED"
    assert again["status"] == "REJECTED"   # MOCK과 달리 '이미 등록됨'으로 해석하지 않는다


def test_state_unreachable_keeps_request_open(db_path):
    def down(request):
        raise httpx.ConnectError("connection refused", request=request)

    client = HttpMissionClient("http://a", transport=httpx.MockTransport(down))
    with TestClient(create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False,
                               waypoints_file=AIRPORT)) as http:
        assert http.get("/api/state").json()["a_connected"] is False
        rec = http.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"}).json()
        assert rec["status"] == "UNCONFIRMED" and rec["mission_id"] is None
        assert "A 상태 조회 실패" in rec["last_error"]


# ----------------------------------------------------------------- 배경 지도
def test_sim_serves_airport_map_for_background(sim):
    m = sim.get("/api/config").json()["map"]
    assert m["resolution"] == 0.05 and m["origin"] == [-18.0, -7.0]
    r = sim.get(m["image_url"])
    assert r.status_code == 200 and r.content.startswith(b"P5\n720 480\n255\n")   # 공항 SIM 원본 PGM 그대로


def test_mock_has_no_map(make_client, mock_a):
    http = make_client(mock_a)
    assert http.get("/api/config").json()["map"] is None
    assert http.get("/api/map/image").status_code == 404


def test_job_not_sent_while_a_down_is_sent_when_a_answers(db_path, gw):
    """A 상태를 못 읽어 보내지 못한 주문은 A가 다시 응답하면 자동 동기화로 보낸다 (중복 위험 없음: A에 간 적 없음)."""
    import asyncio
    up = {"ok": False}

    def maybe(request):
        if not up["ok"]:
            raise httpx.ConnectError("connection refused", request=request)
        return gw.handle(request)

    client = HttpMissionClient("http://a", transport=httpx.MockTransport(maybe))
    app = create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False, waypoints_file=AIRPORT)
    with TestClient(app) as http:
        rec = http.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8"}).json()
        assert rec["status"] == "UNCONFIRMED" and posts(gw, "/v1/jobs") == []
        up["ok"] = True
        svc = app.state.svc
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(svc.sync_with_a(state, min_interval=0)) == 1
        rec = http.get("/api/job-requests").json()[0]
        assert rec["status"] == "ACCEPTED" and rec["mission_id"] == gw.mission_id
        assert len(posts(gw, "/v1/jobs")) == 1


def test_sim_auto_sync_resends_unconfirmed_handoff_a_never_processed(db_path, gw):
    """SIM: A가 처리하지 못한(503) 인계도 같은 event_id로 자동 재전송 → 1번만 수락 (게이트웨이는 같은 요청에 같은 응답)."""
    import asyncio
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    app = create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False, waypoints_file=AIRPORT)
    with TestClient(app) as http:
        order_and_run(http, gw)
        step = gw.arrive()
        gw.fail_next = True
        h = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
        assert h["status"] == "UNCONFIRMED" and gw.accepted == []
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 1
        assert http.get("/api/handoffs").json()[0]["status"] == "ACCEPTED"
        assert gw.accepted == [h["event_id"]]
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 0   # 맞춘 뒤에는 더 보내지 않음


def test_sim_auto_sync_waits_while_a_recovers(db_path, gw):
    import asyncio
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    app = create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False, waypoints_file=AIRPORT)
    with TestClient(app) as http:
        order_and_run(http, gw)
        step = gw.arrive()
        gw.recovery = True
        h = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
        assert h["status"] == "RECOVERY_PENDING"
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 0
        gw.recovery = False
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 1
        assert gw.accepted == [h["event_id"]]


def test_after_completion_run_is_rejected_and_same_order_replays(sim, gw):
    """A 게이트웨이 시험(test_web_gateway.py)과 같은 완료 후 동작: 실행 거부, 같은 주문 재전송은 같은 응답."""
    order_and_run(sim, gw)
    for _ in range(2):
        step = gw.arrive()
        assert sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()["status"] == "ACCEPTED"
    gw.home(); gw.arrive_home()
    r = sim.post("/api/mission/run", json={"mission_id": gw.mission_id}).json()
    assert r["outcome"] == "rejected"
    rec = sim.get("/api/job-requests").json()[0]
    assert sim.post(f"/api/job-requests/{rec['request_id']}/retry").json()["status"] == "ACCEPTED"   # 이미 최종 → 다시 안 보냄


# ----------------------------------------------------------------- PR #25 공동 확인 2: G8 하역 대기 중 A 재시작
def _to_g8_waiting(http, gw):
    order_and_run(http, gw)
    step = gw.arrive()
    assert http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()["status"] == "ACCEPTED"
    return gw.arrive()                                     # G8 도착 → 하역 대기


def test_g8_restart_then_d_confirms_then_rerun_and_unload(sim, gw):
    """WEB_SIM.md(PR #25 54528af): 재시작 → 복구 중(하역 버튼·실행 없음) → D 확인 → 하역 대기 복귀 → 실행 재승인 → 하역 → HOME."""
    step = _to_g8_waiting(sim, gw)
    gw.restart_a()
    a = sim.get("/api/state").json()["a_state"]
    assert a["recovery_required"] and not a["waiting_confirmation"] and not a["run_authorized"]
    assert sim.post("/api/mission/run", json={"mission_id": gw.mission_id}).status_code == 503

    gw.d_confirms()
    a = sim.get("/api/state").json()["a_state"]
    assert not a["recovery_required"] and a["waiting_confirmation"] and not a["run_authorized"]
    assert sim.post("/api/mission/run", json={"mission_id": gw.mission_id}).json()["outcome"] == "accepted"
    h = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert h["status"] == "ACCEPTED"
    gw.home(); gw.arrive_home()
    assert sim.get("/api/state").json()["a_state"]["mission_status"] == "completed"
    assert len(gw.accepted) == 2                           # 적재 1 + 하역 1, 중복 없음


def test_unload_pressed_during_recovery_is_sent_once_with_same_event_after_d_confirms(db_path, gw):
    """복구 중 하역 요청(API·A 응답 없을 때 버튼)은 RECOVERY_PENDING → D 확인 뒤 같은 event_id로 한 번만 전달."""
    import asyncio
    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    app = create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False, waypoints_file=AIRPORT)
    with TestClient(app) as http:
        step = _to_g8_waiting(http, gw)
        gw.restart_a()
        h = http.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
        assert h["status"] == "RECOVERY_PENDING"
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 0   # 복구 중에는 보내지 않음
        gw.d_confirms()
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 1
        assert gw.accepted[-1] == h["event_id"] and gw.accepted.count(h["event_id"]) == 1
        state = http.get("/api/state").json()["a_state"]
        assert asyncio.run(app.state.svc.sync_with_a(state, min_interval=0)) == 0


def test_resume_is_forwarded_once_without_automatic_retry(tmp_path):
    import json
    body = {"mission_id": "m", "attempt_id": "old"}
    sent = []

    def handler(req):
        if req.method == "GET":
            return httpx.Response(200, json={"mission_id": "m", "bag_resume": {"slots": [1], "ready": True}})
        assert req.url.path == "/v1/resume"
        sent.append(json.loads(req.content))
        if len(sent) == 1:
            raise httpx.ReadTimeout("lost")
        if len(sent) == 2:
            return httpx.Response(409, json={"error": "recovery_pending"})
        return httpx.Response(200, json={"outcome": "accepted", "attempt_id": "new"})

    client = HttpMissionClient(transport=httpx.MockTransport(handler))
    with TestClient(create_app(tmp_path / "sim.db", client, "SIM", False)) as api:
        url = "/api/mission/resume"
        assert api.get("/api/state").json()["a_state"]["bag_resume"]["ready"]
        assert api.post(url, json={"mission_id": "m"}).status_code == 422
        assert api.post(url, json=dict(body, force=True)).status_code == 422
        for status in (504, 409, 200):
            assert api.post(url, json=body).status_code == status
        assert sent == [body] * 3


@pytest.mark.parametrize("reply", [
    {"outcome": "accepted"},
    {"outcome": "accepted", "attempt_id": "old"},
    {"outcome": "accepted", "attempt_id": " "},
    {"outcome": "accepted", "attempt_id": True},
    {"outcome": "rejected", "attempt_id": "new"},
])
def test_resume_needs_a_new_attempt_receipt(tmp_path, reply):
    sent = []

    def handler(req):
        if req.method == "GET":
            return httpx.Response(200, json={"mission_id": "m"})
        sent.append(req.url.path)
        return httpx.Response(200, json=reply)

    client = HttpMissionClient(transport=httpx.MockTransport(handler))
    with TestClient(create_app(tmp_path / "sim.db", client, "SIM", False)) as api:
        response = api.post("/api/mission/resume", json={"mission_id": "m", "attempt_id": "old"})
        assert response.status_code == 504
        assert sent == ["/v1/resume"]


@pytest.mark.parametrize("path", ["manual", "startup", "poll"])
def test_restored_handoff_waits_for_reapproval_and_keeps_event_id(db_path, gw, path):
    import asyncio
    from unittest.mock import patch

    client = HttpMissionClient("http://a", transport=httpx.MockTransport(gw.handle))
    app = create_app(db_path=db_path, client=client, run_mode="SIM", auto_sync=False, waypoints_file=AIRPORT)
    with TestClient(app) as http:
        step = _to_g8_waiting(http, gw)
        gw.restart_a()
        body = {"mission_id": gw.mission_id, "step_id": step}
        held = http.post("/api/handoffs", json=body).json()
        assert held["status"] == "RECOVERY_PENDING"
        eid = held["event_id"]
        gw.d_confirms()
        pending = dict(gw.state(), handoff_requires_run=True)
        service = app.state.svc
        with patch.object(gw, "state", return_value=pending):
            if path == "manual":
                http.post(f"/api/handoffs/{eid}/retry").raise_for_status()
            elif path == "startup":
                asyncio.run(service.recover())
            else:
                asyncio.run(service.sync_with_a(pending, min_interval=0))
        assert service.get_handoff(eid)["attempts"] == held["attempts"]
        assert service.get_handoff(eid)["status"] == "RECOVERY_PENDING"
        assert http.post("/api/mission/run", json={"mission_id": gw.mission_id}).json()["outcome"] == "accepted"
        asyncio.run(service.sync_with_a(dict(gw.state(), handoff_requires_run=False), min_interval=0))
        assert service.get_handoff(eid)["status"] == "ACCEPTED"
        assert gw.accepted.count(eid) == 1


@pytest.mark.parametrize("startup", [False, True])
@pytest.mark.parametrize("older", ["job", "handoff"])
def test_reapproval_preserves_held_request_before_unconfirmed_order(sim, gw, monkeypatch, startup, older):
    step = _to_g8_waiting(sim, gw)
    gw.restart_a()
    start = len(gw.requests)
    monkeypatch.setattr("app.requests_service.now", lambda: "01")
    if older == "job":
        first = sim.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G5"}).json()
    else:
        first = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    monkeypatch.setattr("app.requests_service.now", lambda: "02")
    gw.fail_next = True  # 503 before A stores the later order
    second = sim.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G6"}).json()
    assert (first["status"], second["status"]) == ("RECOVERY_PENDING", "UNCONFIRMED")

    def writes(begin):
        return [(p, b) for m, p, b in gw.requests[begin:] if m == "POST" and p != "/v1/run"]

    expected = writes(start)
    begin = len(gw.requests)
    gw.d_confirms()
    state = gw.state
    monkeypatch.setattr(gw, "state", lambda: dict(state(), handoff_requires_run=not gw.authorized))
    svc = sim.app.state.svc
    if startup:
        asyncio.run(svc.recover())
    else:
        asyncio.run(svc.sync_with_a(gw.state(), min_interval=0))
    # The later order must not pass either a held order or a handoff awaiting approval.
    replayed = writes(begin)
    assert replayed == expected[:len(replayed)]
    if older == "handoff":
        assert replayed == []

    assert sim.post("/api/mission/run", json={"mission_id": gw.mission_id}).json()["outcome"] == "accepted"
    asyncio.run(svc.sync_with_a(gw.state(), min_interval=0))
    assert writes(begin) == expected


@pytest.mark.parametrize("startup", [False, True])
def test_recovering_mission_keeps_handoff_ahead_of_later_order(sim, gw, startup):
    step = _to_g8_waiting(sim, gw)
    gw.restart_a()
    held = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    gw.fail_next = True
    later = sim.post("/api/job-requests", json={"pickup": "S2", "dropoff": "G6"}).json()
    assert (held["status"], later["status"]) == ("RECOVERY_PENDING", "UNCONFIRMED")
    sim.app.state.db.execute("UPDATE handoff_events SET created_at='01' WHERE event_id=?",
                             (held["event_id"],))
    service = sim.app.state.svc
    if startup:
        asyncio.run(service.recover())
    else:
        asyncio.run(service.sync_with_a(gw.state(), min_interval=0))
    assert service.get_job_request(later["request_id"])["attempts"] == 1
    assert service.get_handoff(held["event_id"])["attempts"] == 1

    gw.d_confirms()
    assert sim.post("/api/mission/run", json={"mission_id": gw.mission_id}).json()["outcome"] == "accepted"
    begin = len(gw.requests)
    assert asyncio.run(service.sync_with_a(gw.state(), min_interval=0)) == 2
    writes = [body for method, _, body in gw.requests[begin:] if method == "POST"]
    assert writes[0]["event_id"] == held["event_id"]
    assert writes[1]["job_id"] == later["job_id"]


def test_sync_keeps_inflight_order_ahead_of_unconfirmed_handoff(sim, gw):
    step = _to_g8_waiting(sim, gw)
    gw.fail_next = True
    order = sim.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G5"}).json()
    event = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert order["status"] == event["status"] == "UNCONFIRMED"
    # The original /v1/jobs request is still on the wire while polling retries the handoff.
    db = sim.app.state.db
    db.execute("UPDATE job_requests SET status='PENDING_SEND', created_at='01' WHERE request_id=?",
               (order["request_id"],))
    service = sim.app.state.svc
    assert asyncio.run(service.sync_with_a(gw.state(), min_interval=0)) == 0
    assert service.get_job_request(order["request_id"])["status"] == "PENDING_SEND"
    assert service.get_handoff(event["event_id"])["attempts"] == 0
    db.execute("UPDATE job_requests SET status='UNCONFIRMED' WHERE request_id=?", (order["request_id"],))
    assert asyncio.run(service.sync_with_a(gw.state(), min_interval=0)) == 2
    assert service.get_job_request(order["request_id"])["status"] == "ACCEPTED"
    assert service.get_handoff(event["event_id"])["status"] == "ACCEPTED"


def test_unconfirmed_manual_handoff_cannot_overtake_pending_order(sim, gw, monkeypatch):
    step = _to_g8_waiting(sim, gw)
    monkeypatch.setattr("app.requests_service.now", lambda: "2026-12-17T00:00:00")
    gw.fail_next = True
    order = sim.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G5"}).json()
    monkeypatch.setattr("app.requests_service.now", lambda: "2026-12-17T00:00:01")
    event = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert order["status"] == event["status"] == "UNCONFIRMED"
    retry = sim.post(f"/api/handoffs/{event['event_id']}/retry").json()
    assert retry["attempts"] == 0 and retry["status"] == "UNCONFIRMED"
    assert sim.post(f"/api/job-requests/{order['request_id']}/retry").json()["status"] == "ACCEPTED"
    assert sim.post(f"/api/handoffs/{event['event_id']}/retry").json()["status"] == "ACCEPTED"


@pytest.mark.parametrize("startup", [False, True])
def test_new_final_handoff_waits_for_earlier_unconfirmed_order(sim, gw, startup):
    step = _to_g8_waiting(sim, gw)
    gw.fail_next = True  # A has not stored the extra order. A final handoff could close the mission.
    order = sim.post("/api/job-requests", json={"pickup": "S1", "dropoff": "G5"}).json()
    assert order["status"] == "UNCONFIRMED"
    begin = len(gw.requests)
    event = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert not [body for method, _, body in gw.requests[begin:] if method == "POST"]
    assert event["status"] == "UNCONFIRMED" and event["attempts"] == 0
    svc = sim.app.state.svc
    if startup:
        asyncio.run(svc.recover())
    else:
        asyncio.run(svc.sync_with_a(gw.state(), min_interval=0))
    writes = [body for method, _, body in gw.requests[begin:] if method == "POST"]
    assert len(writes) == 2
    assert writes[0]["job_id"] == order["job_id"]
    assert writes[1]["event_id"] == event["event_id"]
    assert svc.get_job_request(order["request_id"])["status"] == "ACCEPTED"
    assert svc.get_handoff(event["event_id"])["status"] == "ACCEPTED"


def test_startup_keeps_unbound_order_ahead_of_current_handoff_with_old_mission_held(sim, gw):
    step = _to_g8_waiting(sim, gw)
    db = sim.app.state.db
    db.execute("INSERT INTO handoff_events(event_id, mission_id, step_id, status, created_at, updated_at) "
               "VALUES ('old-event', 'old-mission', 'old-step', 'RECOVERY_PENDING', '01', '01')")
    db.execute("INSERT INTO job_requests(request_id, pickup, dropoff, status, job_id, created_at, updated_at) "
               "VALUES ('extra', 'S1', 'G5', 'PENDING_SEND', 'JOB-EXTRA', '02', '02')")
    begin = len(gw.requests)
    event = sim.post("/api/handoffs", json={"mission_id": gw.mission_id, "step_id": step}).json()
    assert event["attempts"] == 0
    svc = sim.app.state.svc
    assert asyncio.run(svc.recover()) == {"job_requests": 0, "handoffs": 0}
    assert not [body for method, _, body in gw.requests[begin:] if method == "POST"]
    # Normal polling scopes replay to the current mission and can now bind the order.
    assert asyncio.run(svc.sync_with_a(gw.state(), min_interval=0)) == 2
    writes = [body for method, _, body in gw.requests[begin:] if method == "POST"]
    assert writes[0]["job_id"] == "JOB-EXTRA"
    assert writes[1]["event_id"] == event["event_id"]
    assert svc.get_handoff("old-event")["status"] == "RECOVERY_PENDING"
