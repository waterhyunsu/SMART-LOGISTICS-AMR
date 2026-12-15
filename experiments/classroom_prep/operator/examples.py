"""A/E MOCK exchange examples. No server or device. Use only synthetic identifiers."""
from dataclasses import asdict
import json
from operator_mock import MockLedger, OperatorMock, Rejected


def scenarios():
    ledger = MockLedger()
    a = OperatorMock(ledger)
    events = []
    def record(label, value):
        events.append(dict(example=label, response=value))
    def ready():
        a.observe_readiness(True)
        a.review_idle(approved=True,no_active_goal=True,no_pending_dispatch=True)
    def submit(cmd, dest, expected_error=None, revision=a.MAP):
        req = dict(command_id=cmd,waypoint_id=dest,map_revision=revision)
        try:
            response = asdict(a.submit_request(req))
        except Rejected as exc:
            assert str(exc) == expected_error
            response = dict(rejected=str(exc))
        else:
            assert not expected_error
        events.append(dict(request=req,response=response))
        return response
    submit("A01","S1","not_ready")
    ready()
    submit("A02","S1","unknown_stop_or_map","map-old")
    trip=submit("A03","S1")
    replay = submit("A03", "S1")
    assert replay == trip
    submit("A03","HOME","command_id_conflict")
    submit("A04","HOME","owner_busy")
    matched = a.result("A03", "wrong", "ARRIVED")
    assert not matched
    record("오래된 UUID로 도착 수신 후 조회",asdict(a.status("A03")))
    arrived = a.result("A03", trip["goal_uuid"], "ARRIVED")
    assert arrived
    record("일치하는 도착 수신 후 조회",asdict(a.status("A03")))
    assert ledger.mock_accepts==1
    home=submit("A05","HOME")
    assert ledger.mock_accepts==2 and trip["goal_uuid"]!=home["goal_uuid"]
    returned = a.result("A05", home["goal_uuid"], "ARRIVED")
    assert returned
    record("별도 HOME 도착",asdict(a.status("A05")))
    later=submit("A06","S1")
    a=OperatorMock(ledger)
    late = a.result("A06", later["goal_uuid"], "ARRIVED")
    assert not late
    record("A 모의 재시작 뒤 지연 수신",asdict(a.status("A06")))
    assert a.status("A06").state=="REVIEW"
    submit("A07","HOME","not_ready")
    return dict(mode="MOCK",motion_authorized=False,examples=events)


if __name__=="__main__":
    print(json.dumps(scenarios(),ensure_ascii=False,indent=2))
