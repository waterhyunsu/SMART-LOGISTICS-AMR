# A-1 · 물류 미션과 무적재 이동의 동시 실행 차단

**브라우저 → E FastAPI (8000) → A 통합 MOCK (18766)**

아래는 ROS 없이 확인하는 방법이다. D와 가짜 Nav2까지 연결하거나 최종 보고 유실을 재현하려면 [별도 통합 서버](../dispatch/UNIFIED_MOCK.md)로 터미널 1을 교체한다. 두 A 서버는 동시에 실행하지 않는다. 지도 버전은 선택한 서버의 context에서 읽는다.

물류와 무적재 요청을 같은 A 프로세스에 보낸다. A는 [#50 이동 API](../../../docs/REAL_NAVIGATION_API.md)와 물류 실행이 **한 번에 기체 한 대를 한 작업에만 배정**하도록 SQLite에 점유를 먼저 기록한다. UI의 버튼이 늦게 잠겨도 이 규칙이 적용된다.

- [combined_mock.py](combined_mock.py)는 무적재 명령과 물류 실행을 같은 장부에서 판정한다. 물류 진행과 센서는 E의 `MockMissionManager`로 모사한다. 자동 출발은 꺼져 있다.
- [combined_web.py](combined_web.py)는 E의 기존 FastAPI에 물류용 `HttpMissionClient`를 주입한다. E가 개발한 무적재 클라이언트도 같은 `http://127.0.0.1:18766`을 사용하도록 연결한다. 이 실행기는 물류 서버를 확인한 뒤 같은 주소로 무적재 요청을 보낸다. 셸에 남은 `NAV_MODE`, `NAV_A_URL`, 지도·지점 환경 변수는 실행기 안에서만 무시한다. 기본 E 단독 MOCK이나 [무적재 전용 서버](../../../ros2_ws/src/mission_manager/NAVIGATION_MOCK.md)를 따로 띄우면 두 요청의 장부가 달라진다.
- 이 시험은 명령의 상호 배제만 확인한다. 물류 지도와 무적재 좌표는 각각의 합성값이다. 두 화면의 실제 위치 일치, 센서, 제동, 주행 성능은 검증하지 않는다. ROS·SIM·REAL 연결과 공용 설정 변경은 필요 없다.

## 1. 실행

Ubuntu 24.04 또는 WSL 안에서 모든 터미널을 저장소 루트에 연다. Python 3.12가 필요하다. 기존 가상환경이 있으면 그 환경의 실행 경로를 사용한다.

```bash
python3 -m venv web_control/.venv
web_control/.venv/bin/python -m pip install -r web_control/requirements.txt aiohttp
```

**터미널 1 · A**  `hold`는 이동이 먼저 끝나 버리지 않도록 기다린다. 자동 도착은 `arrive`, 장애물 대기를 거쳐 도착하는 시험은 `obstacle`이다.

```bash
export PYTHONPATH=ros2_ws/src/mission_manager:web_control
A_DB="$(mktemp -d)/a.sqlite"
echo "$A_DB"
web_control/.venv/bin/python experiments/classroom_prep/operator/combined_mock.py --database "$A_DB" --scenario hold
```

**터미널 2 · E**  실행기는 A의 두 응답이 모두 MOCK일 때만 새 E 시험 DB를 연다. 기존 사용자 DB를 지정하지 않는다.

```bash
export PYTHONPATH=ros2_ws/src/mission_manager:web_control
web_control/.venv/bin/python experiments/classroom_prep/operator/combined_web.py --database "$(mktemp -d)/e.sqlite"
```

관제는 [PC 화면](http://127.0.0.1:8000/), 인계는 [인계 화면](http://127.0.0.1:8000/handoff)에서 확인한다. E의 로컬 `/navigate`가 없어도 아래 HTTP 시험은 가능하다. 브라우저는 E만 호출한다.

## 2. 양방향 재현

**터미널 3**에서 주문 한 건을 등록한다. 등록만으로는 기체를 점유하지 않는다. 아래 `move`는 E에서 A로 전송하는 동작을 대신한다.

```bash
A=http://127.0.0.1:18766
E=http://127.0.0.1:8000
job=$(curl -fsS "$E/api/job-requests" -H 'Content-Type: application/json' -d '{"pickup":"PICKUP_1","dropoff":"DROP_1"}')
mission=$(echo "$job" | python3 -c 'import sys,json; print(json.dumps({"mission_id":json.load(sys.stdin)["mission_id"]}))')
run_mission() {
  curl -isS "$E/api/mission/run" -H 'Content-Type: application/json' -d "$mission"
  echo
}
move() {
  curl -isS "$A/v1/navigation/commands" -H 'Content-Type: application/json' -d '{"command_id":"A1-01","waypoint_id":"S1","map_revision":"classroom-example-01"}'
  echo
}
```

| 시험 순서 | 먼저 보낸 요청 | 나중에 보낸 요청 |
|---|---|---|
| `move` 후 `run_mission` | 무적재 `ACCEPTED` | E 물류 HTTP 200, `outcome=rejected`, `reason=owner_busy`. 실행 승인·출발 없음 |
| `run_mission` 후 `move` | 물류 `outcome=accepted` | A 무적재 HTTP 409, `error=conflict`, `reason=owner_busy`. 이동 접수·송신 없음 |

두 시험은 **독립 실행**한다. 첫 시험을 끝내고 Ctrl+C로 E와 A를 종료한 뒤 각각 새 시험 DB로 1절의 두 서버를 띄우고 주문부터 다시 등록한다. 재시작 복구 시험에서는 **같은 A DB**를 유지한다.

- 물류 점유는 실행 승인 전에 확보한다. 최초 실행이 명확하게 거절되면 반환한다. 승인 후에는 인계 대기·복귀·복구 확인 중에도 유지한다. 최종 HOME 복귀가 완료되거나 HOME이 하역지이면 마지막 인계가 끝나야 해제한다.
- 무적재 점유는 접수부터 도착까지 유지한다. 장애물 대기·취소 처리 중에도 물류 실행을 거절한다. `FAILED`, `CANCELED`, `REVIEW`는 확인 없이 잠금을 해제하지 않는다. 거절된 무적재 ID는 계속 같은 거절을 반환한다. 잠금 해제 뒤에는 사용자가 새로 요청해야 한다.
- E는 무적재 명령이 활성 상태이거나 결과가 불확실하면 물류의 신규 실행을 잠근다. 물류가 이미 점유한 경우에는 기존 인계·재승인 절차를 유지한다. `ready=false`만으로 모든 인계 버튼을 잠그면 안 된다. 거절 후에는 양쪽 상태를 다시 조회한다. 자동으로 재실행하지 않는다.

## 3. 재시작과 정리

물류 복구 대기에는 신규 주문을 받지 않는다. 통신 중단 중 E가 보관한 신규 주문도 `409 recovery_pending`으로 대기한다. 이미 접수된 동일 주문은 기존 결과를 돌려준다. A가 확인한 [복구 사유와 관제 동작](../dispatch/UNIFIED_MOCK.md#pr-61에서-a가-확인한-항목)을 함께 확인한다.

물류 실행 중 A 서버를 종료하고 터미널 1의 마지막 명령만 다시 실행한다. 같은 `A_DB`를 사용한다. 무적재 이동 중에 재시작하는 경우와 아래 차이를 확인한다.

| 상태 | A 응답과 E 확인 사항 |
|---|---|
| 물류 진행 중 준비 신호 소실 | A는 실행 승인 후에도 장부와 최신 신호를 확인한다. 위치·장치·주행 준비·승인·지도 버전 중 하나라도 유효하지 않으면 합성 이동 진행과 새 인계 처리를 중단한다. 신호가 복구돼도 자동으로 재개하지 않는다. |
| 물류 중단 후 재시작 | 물류 대역의 주문과 진행 상태는 메모리에서 사라지고 장부에 점유가 남는다. `GET /v1/state`는 `recovery_required=true`, `ready=false`, `run_authorized=false`다. 새 세션에서는 `robot`을 생략한다. 위치는 미확인으로 표시하고 HOME을 추정하지 않는다. |
| 인계 처리 후 점유 해제 저장 실패 | 그 세션에서 처리된 인계는 같은 이벤트 ID로 기존 결과를 조회할 수 있다. 새 인계는 HTTP 409 `recovery_pending`으로 막는다. 저장소 복구 후에도 자동으로 점유를 해제하지 않는다. |
| 무적재 미완료 명령 | 해당 명령은 `REVIEW`로 전환된다. 원래 명령 ID로 조회한다. |

`recovery_required=true`이면 실행과 새 인계를 모두 잠근다. 무적재 context의 `owner_busy`는 물류 점유가 남았다는 뜻이다. 단독으로 물류의 진행 여부를 나타내지는 않는다.

중단된 **로컬 MOCK** 시험을 정리할 때만 두 서버를 모두 종료하고 터미널 1에서 아래 첫 명령으로 점유한 미션과 토큰을 확인한다. 해당 실험의 미션이 종료됐음을 확인한 뒤 두 번째 명령의 `TOKEN`을 조회한 값으로 바꿔 실행한다. 도착이나 물류 완료로 기록되지 않는다.

```bash
web_control/.venv/bin/python -m mission_manager.navigation_mock --database "$A_DB" --logistics-status
web_control/.venv/bin/python -m mission_manager.navigation_mock --database "$A_DB" --confirm-logistics-idle TOKEN
```

조회와 정리는 기존 전용 장부만 연다. 경로가 없거나 비어 있는 파일, 다른 용도의 DB, 사용 중인 장부는 거부한다. `--logistics-status`는 무적재 명령을 변경하지 않는다. 토큰과 DB는 공유하지 않는다.

무적재 잠금 정리는 [기존 명령별 확인 절차](../../../ros2_ws/src/mission_manager/NAVIGATION_MOCK.md)를 따른다. 브라우저에서 강제로 해제할 수 없다.

### A-5·6 미접수 확인 연습

터미널 3에서 `curl -i "$A/v1/navigation/commands/A05"`로 **사용한 적 없는** ID의 404를 확인한다. 수신한 영수증이 있는 ID라면 잠금을 유지하고 서버와 장부를 대조한다. 이 경우 아래 절차를 진행하지 않는다.

[미접수 확인 절차](../../../ros2_ws/src/mission_manager/NAVIGATION_MOCK.md#404가-계속되는-명령-id-확인)에 따라 A·D·E가 미접수와 대기 중인 전송이 없음을 확인하고, 점유가 없는 상태에서 두 서버를 종료한다. 터미널 1에서 기존 A 장부 경로 `$A_DB`를 유지한다. 새 임시 DB를 만들지 않는다.

```bash
web_control/.venv/bin/python -m mission_manager.navigation_mock --database "$A_DB" --retire-missing A05 --reconciled
web_control/.venv/bin/python experiments/classroom_prep/operator/combined_mock.py --database "$A_DB" --scenario hold
```

터미널 3에서 같은 ID를 다시 조회하면 HTTP 409와 `retired_command`가 나와야 한다. 여기까지는 A의 HTTP 응답을 확인한다. E 화면 연동 시 종결 결과가 표시되고 이전 요청이 자동으로 재전송되지 않는지 별도로 확인한다.

## 4. 자동 검증

저장소 루트에서 실행한다. 테스트가 별도 포트와 임시 DB를 사용한다.

```bash
PYTHONPATH=ros2_ws/src/mission_manager:web_control web_control/.venv/bin/python -m pytest -q experiments/classroom_prep/operator
```

A의 [점유·저장 실패 시험](../../../ros2_ws/src/mission_manager/test/test_robot_owner.py)과 [WebMission의 합성 주행 응답 시험](../../../ros2_ws/src/mission_manager/test/test_web_robot_owner.py)은 Jazzy 워크스페이스의 `mission_manager` 테스트에 포함된다. 공항 SIM의 독립 게이트웨이에는 무적재 경로를 열지 않는다.

## 5. E 화면 적용 기준 · 12월 17일 확인 요청

아래 기준은 v1의 A HTTP MOCK에 적용한다. [별도 A·D 연동 검사](../dispatch/README.md#단일-목표-취소와-정지-확인)는 D의 접수와 가짜 Nav2 수락이 끝나야 취소를 허용한다. E는 상태 이름만으로 취소 가능 여부를 판단하지 않고 최신 `can_cancel`을 확인한다. 실차 취소 시점과 응답 시간 상한은 미검증이다.

| 항목 | E가 적용할 동작 |
|---|---|
| A-1 | 상태 조회 사이에 다른 단말에서 실행할 수 있다. A의 최종 응답으로 판정하고 물류는 HTTP 200이어도 `outcome`을 검사한다. |
| A-2 | 명령 ID가 일치하고 `can_cancel=true`일 때만 취소한다. MOCK의 `ACCEPTED`, `NAVIGATING`, `WAITING_OBSTACLE`에서 가능하다. `CANCELING`부터는 결과를 조회한다. |
| A-3 | 재취소는 현재 영수증을 반환한다. 재전송 자체로는 새 취소를 만들지 않지만 그 사이 실제 상태 전이로 `revision`은 달라질 수 있다. E의 3초는 결과 미확인으로 전환하는 화면 기준이다. 기존 ID부터 조회한다. |
| A-4 | 진행 중 지도 버전이 바뀌거나 지점이 사라지면 A가 관측 시 `REVIEW`로 전환한다. 이전 지도의 새 요청은 `unknown_stop_or_map`이다. E는 이전 선택을 지우고 조회한다. |
| A-5·6 | 접수 여부가 불분명한 404는 ID를 보존하고 재조회와 관제 안내를 제공한다. 브라우저에서 재송신하거나 새 ID를 발급하지 않는다. 영수증을 받은 뒤의 404도 잠금을 유지하고 장부·서버 연결을 대조한다. 미접수 종결은 A 확인 대상이다. |
| A-7 | A가 새 요청과 첫 취소 직전에 다시 확인한다. E는 `owner_busy`·`cancel_unavailable` 등을 받으면 즉시 갱신한다. |
| A-8~10 | v1 필드는 유지한다. 현재 지점 추정은 생략하고 확인된 좌표와 마지막 도착 기록을 구분한다. context는 조회 순서, 영수증은 같은 명령의 `revision`으로 늦은 응답을 버린다. 실패·취소의 재승인 안내는 해당 영수증과 최신 준비 상태를 함께 본다. |

`REVIEW`에서는 context의 `review`로 안내한다. 유효한 새 이동 요청은 `not_ready`로 거절될 수 있다. E의 32자리 소문자 16진수 ID는 v1에 적합하다.
