# A↔E 공항 SIM 연결 계약

한 미션에 여러 주문을 접수한다. 웹에서 작업 요청을 한 번 누르면 수거·전달 한 쌍이 등록된다. E의 FastAPI 서버가 HTTP/JSON으로 A에 요청한다. 브라우저는 기존 E 주소와 WebSocket을 사용한다. A는 C에서 방문 순서를 받아 승인하고 D에 목표를 보낸다. 작업자 인계가 도착하면 A의 기존 SQLite 원장에서 결과를 확정한다.

## 공항 시연 기본 흐름

[센서 감시와 취소를 함께 켜는 실행](#선택-실행)을 따른다. 아래 가방 이탈 예시는 적재 상한 1이다. 두 주문 동시 적재 시 A와 C 양쪽에 `max_payload_bags:=2`를 지정한다. E와 C, D에는 같은 시연의 지도와 지점, 비용표를 사용한다.

- `--sim-bag-stop`에서 `auto_dispatch=true`가 된다. A가 이번 실행에서 처음 접수한 주문만 자동 시작 대상으로 삼는다. 모든 잔여 단계가 적용된 계획에 있고 적재함과 주행 서비스가 준비돼야 목표를 발행한다. 재시작한 DB의 이전 주문은 자동 재개하지 않는다.
- 키오스크에서 주문을 추가하면 현재 목표를 유지하고 해당 인계가 끝난 뒤 최신 계획을 적용한다. 휴대폰 확인과 도착 후 수신한 두 칸의 상태가 일치해야 다음 단계로 넘어간다.
- 관제 `POST /v1/hold`는 `mission_id`를 받고 `hold_id`를 돌려준다. `control_hold.confirmed`는 기존 목표의 종료 또는 미송신이 확인된 경우에만 참이다. `can_release`에서 적재함과 서비스 준비도 확인한다. D의 목표 종료와 바퀴의 물리적 정지 여부는 구분한다.
- `POST /v1/release`에 같은 `mission_id`와 최신 `hold_id`를 보낸다. `separate_recovery`가 참이면 관제 정지만 해제한다. 가방 이탈이나 별도 복구는 해당 절차가 필요하다. 관제 요청은 자동 재전송하지 않는다. 미확인 시 `GET /v1/state`로 조회한다.
- `/airport/world_odom`은 시뮬레이터의 위치 표시용이다. A의 도착이나 인계 확정에 쓰지 않는다.

## 실행

아래 기본 명령과 수동 실행 예시는 `--sim-bag-stop`을 끈 기존 연동 점검용이다.

공항 SIM 지도와 초기 자세를 준비하고 C와 D를 먼저 시작한다. C와 A에 같은 비용표 파일을 지정하고, D에는 그 지점 파일과 `wait_for_nav2_before_dispatch:=true`를 사용한다. 첫 시연은 HOME에서 시작한다. [공항 SIM 환경과 초기 자세 확인](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/tree/9751721d79a9fc3baafb358c8534e79e4a068f6f/experiments/airport_sim)

A 게이트웨이의 추가 Ubuntu 패키지는 `python3-aiohttp`다. Jazzy 환경에서 처음 준비하는 PC는 `ros2_ws`에서 `rosdep install --from-paths src --ignore-src -y`를 실행한 뒤 `colcon build --symlink-install`로 빌드한다.

아래 명령은 빌드한 워크스페이스의 `install/setup.bash`를 적용하고, C·D와 같은 격리된 SIM 도메인에서 실행한다. `COST`는 C가 사용 중인 공항 비용표 JSON, `MISSION_DB`는 쓰기 가능한 SQLite 파일 경로다. 새 미션은 새 파일, 재시작은 동일 파일을 지정한다.

```bash
: "${COST:?C가 사용하는 비용표 JSON 경로를 설정하세요}"
: "${MISSION_DB:?이번 미션의 SQLite 파일 경로를 설정하세요}"
ros2 run mission_manager mission_web_gateway --cost-snapshot "$COST" \
  --ros-args -p use_sim_time:=true -p "database_path:=$MISSION_DB"
```

A 게이트웨이가 Mission Manager 인스턴스 하나를 실행한다. 같은 네임스페이스에 기존 A 실험 실행기를 함께 띄우면 두 인스턴스가 D의 이벤트를 나눠 받을 수 있으므로 A는 이 실행기 하나만 사용한다. HTTP 기본 주소는 `http://127.0.0.1:8765`이고 `--port`로 포트를 바꿀 수 있다. E 서버도 같은 PC에서 실행하거나, E 서버 PC에서 A의 로컬 포트로 SSH 터널을 연결한다. 브라우저 PC의 localhost와 구분한다.

## E의 MissionClient가 호출할 API

POST 본문은 `application/json`으로 보낸다. E는 최초 전송 전에 A에서 읽은 `mission_id`를 자신의 요청 기록에 저장하고 재전송에도 동일한 값을 쓴다. E가 좌표·실행 승인·비용표 버전을 추정할 필요는 없다.

| E 동작 | 요청 | 결과 |
|---|---|---|
| 화면 갱신 | `GET /v1/state` | A의 상태 객체를 E의 `a_state`에 넣는다. `mission_id`, `steps`, `jobs`, `order`, `current_goal`, `waiting_confirmation`, `run_authorized`, `plan_status`, `cost_revision`, `recovery_required`를 제공한다. |
| 주문 등록 | `POST /v1/jobs` · `{"mission_id":"…","job_id":"JOB-1","pickup":"S4","dropoff":"G8"}` | `{"outcome":"accepted","mission_id":"…","job_id":"JOB-1"}`. A가 기존 E 형식의 `JOB-1-PICKUP`, `JOB-1-DROPOFF`를 생성한다. 같은 주문 재전송은 같은 응답을 돌려준다. 접수 직후 C의 계산은 비동기로 진행한다. |
| 미션 실행 | `POST /v1/run` · `{"mission_id":"…"}` | `{"outcome":"accepted" 또는 "rejected","reason":"…"}`. C의 계획 승인과 C·D 서비스 준비를 확인한다. `ready`는 서비스 탐색 결과이며 실제 송신 시 D가 Nav2 상태를 다시 검사한다. 최초 계획 계산 중이면 계획 적용 후 다시 실행을 요청한다. |
| 적재·하역 확인 | `POST /v1/handoffs` · `{"mission_id":"…","step_id":"JOB-1-PICKUP","event_id":"…"}` | `{"outcome":"accepted" 또는 "rejected" 또는 "conflict"}`. 도착 전 인계는 거부된다. 재전송에는 같은 세 ID를 사용한다. |

다른 미션 ID 또는 같은 `job_id`로 수거·전달 지점을 변경한 요청은 HTTP 409 `error=conflict`, 잘못된 입력은 422다. 중복이라는 문구만으로 접수를 성공 처리하지 않는다. 복구 제한에 걸린 새 요청은 409 `error=recovery_pending`이며, 이미 처리한 인계는 복구 중에도 기존 결과를 받는다. 주문·인계의 시간 초과·연결 유실·5xx는 결과 미확인으로 기록하고 같은 요청을 재전송한다. 재출발은 상태를 먼저 조회한다. A 재시작 뒤에는 실행 승인을 다시 받아야 하고, 외부 상태 확인이 필요한 목표는 기존 복구 정책을 따른다.

## 공항 웹 다중 주문 재현 (초기 2건 + 주행 중 1건)

[공항 SIM](../../../experiments/airport_sim/README.md)의 13개 지점과 `measurement_inputs.zip`의 비용표를 사용한다. 동시 적재량은 **가방 1개**로 맞춘다. 이는 공항 지도에서 재계획 동작을 확인하기 위한 설정이다. 실차 지도나 공항 5건 실험과 조건이 다르다.

1. 위 실행 절차에서 C와 A **양쪽**의 ROS 인자에 `-p max_payload_bags:=1`을 추가한다. D의 `waypoints_file`은 `experiments/airport_sim/assets/waypoints.yaml`로 설정한다. [E 서버](../../../web_control/README.md)는 새 DB와 `RUN_MODE=SIM`으로 실행한다.
2. 웹에서 `S4 → G8`을 요청하고 계획 적용을 기다린다. `S2 → G6`도 요청한다. 두 주문이 모두 계획에 포함되면 **미션 실행 요청**을 한 번 누른다.
3. S4 도착 후 **적재 확인**을 누른다. G8로 이동하는 동안 `S4 → G7`을 새로 요청한다. A의 `plan_status`가 `deferred`로 바뀌어도 기존 목표와 계획 버전은 그대로여야 한다.
4. G8에 도착하고 **하역 확인**을 누르기 전까지 다음 목표가 없어야 한다. 하역 확인 후 새 계획이 적용되면 추가 주문인 `S4 → G7`을 먼저 처리하고 `S2 → G6`을 처리한다. 수거와 전달마다 해당 주문의 버튼을 누른다.
5. 완료 기준은 주문 3건, 인계 수락 6건, D의 송신과 성공 UUID 7쌍(`S4 → G8 → S4 → G7 → S2 → G6 → HOME`), 최종 `completed`다. 주문별로 계획 적용을 기다렸다면 v2에서 v3으로 전환된다. 빠르게 연속 접수하면 중간 계획이 생략될 수 있다.

### 접수와 출발 조건

- 동일 미션에서 같은 주문 ID와 같은 지점으로 재전송하면 재계산하지 않는다. 새 주문은 새로운 ID를 쓴다. 복구 중에는 새 접수를 보류한다. 모든 작업의 인계가 끝난 뒤에는 HOME 복귀 중이거나 완료된 미션에 새 주문을 추가할 수 없다.
- C의 완전탐색은 현재 진행 중인 단계와 완료 단계를 제외하고 최대 8단계를 받는다. 새 주문 2단계를 포함해 한도를 초과하면 A는 저장 전에 HTTP 409로 거절한다. 동시 적재 한도와 별개의 제한이다.
- 접수 성공은 계획 승인과 구분한다. 계산이 끝나기 전에 인계하면 다음 송신은 계산을 기다린다. 계산 실패나 재시작으로 일부 주문이 계획에 빠졌다면 이전 경로로 출발하지 않는다. 서비스 복구 후 **미션 실행 요청**으로 재계산을 요청하고 계획이 준비되면 다시 승인한다. 출발점은 현재 목표, 마지막으로 인계한 지점, 첫 출발 HOME 순으로 결정한다.

## G8 하역 대기에서 A 재시작

같은 미션 DB로 A를 다시 띄우면 A 게이트웨이가 저장된 목표 UUID를 기존 ROS 2 `LookupGoal`로 D에 조회합니다. 조회 중에는 실행 버튼을 비활성화합니다. 응답이 없거나 D가 도착을 확인할 수 없으면 복구 대기와 기존 목표를 유지합니다. 새 목표 송신이나 주행 재시도는 복구 조회로 승인되지 않습니다.

D가 기존 G8 목표의 도착을 확인하면 `GET /v1/state`에서 `recovery_required=false`와 `waiting_confirmation=true`가 반환됩니다. 이때 로봇은 도착했지만 실행 승인은 복원되지 않아 `run_authorized=false`, `handoff_requires_run=true`입니다. 현장 화면은 하역 대기를 표시하고, 운영자가 미션 실행을 다시 승인해 `handoff_requires_run=false`가 되면 하역 확인을 허용합니다. 재승인 전 새 인계에 A는 HTTP 409 `recovery_pending`을 반환하며 이벤트를 기록하지 않습니다. 이미 기록한 인계는 같은 ID로 원래 결과를 조회할 수 있고, 보류된 ID는 재승인 뒤 다시 쓸 수 있습니다. 그때 HOME 복귀 목표가 발행됩니다. E는 별도 복구 조회 API를 호출할 필요 없이 같은 미션 ID와 기존 인계 재전송 규칙을 유지합니다.

## 주행 결과 유실과 인계 직전 연결 단절

A가 재시작되지 않아도 기존 승인을 잃을 수 있다. 복구 조회와 이동 명령을 구분한다.

| 관측 | A의 처리 | 직원·관제의 다음 행동 |
|---|---|---|
| 주행 중 D 조회에서는 도착했지만 최종 성공 이벤트가 오지 않음 | 첫 도착 응답 수신부터 `timeout_sec`(기본 5초) 동안 이벤트를 기다린다. 반복 응답으로 이 기한을 늘리지 않는다. 기한이 지나거나 D가 다시 실행 중이라고 보고하면 기존 목표로 복구 대기에 들어간다. | 이전 목표 UUID를 **새 확인 ID**로 다시 조회한다. 도착이 확인될 때까지 하역하거나 새 목표를 보내지 않는다. |
| 복구 조회에서 작업 지점 도착 확인 | `waiting_confirmation=true`, `handoff_requires_run=true`가 된다. 이미 저장된 인계 대기는 뒤늦은 미도착 응답으로 지우지 않는다. | 미션 실행을 다시 승인하고, 센서 감시 중이면 도착 확인 뒤 받은 정상 표본을 대조한 후 해당 작업만 인계한다. 별도 HOME 목표가 도착한 경우는 미션 완료다. |
| 인계 직전에 필요한 서비스가 끊김 | 실행 승인 중 확인된 준비 상실은 승인을 철회한다. 인계 요청과 상태 조회도 이 조건을 확인한다. 이미 확정된 이벤트의 조회는 허용한다. | 연결이 돌아와도 자동 인계하지 않는다. 서비스 복구와 재승인 뒤 보류된 이벤트 ID를 다시 사용한다. |
| 이동 중 가방 이탈로 중단된 시도의 재개 | 기존 가방 재개 요건과 함께 D의 활성 목표·지연 송신 부재 근거를 **조회 시작부터 2초 미만**만 사용한다. | 원래 칸을 복원한다. 근거가 만료되면 다시 조회하고 명시적으로 재개를 승인한다. 단순 연결 복구, 결과 유실, 재시작만으로는 이 재개 경로를 열지 않는다. |

[결과·승인 순서 시험](test/test_navigation_timing.py)과 [복구 후 상태 보존 시험](test/test_recovery_integration.py)은 MOCK이다. 5초는 이벤트 수신 대기 시간이며 주행 완료 시간이나 실차 제동 한도가 아니다.

## 첫 주문의 완료 기준

1. E의 SIM 설정에 공항 Waypoint 파일의 ID와 좌표를 읽어 `S4 → G8`을 선택할 수 있게 한다.
2. 등록 후 계획이 적용되어도 `현재 목표 없음`으로 대기한다. 웹에서 미션 실행을 요청한 뒤 S4로 출발한다.
3. `waiting_confirmation=true`이고 현재 단계가 PICKUP이면 적재 확인, DROPOFF이면 하역 확인을 표시한다. 해당 확인 전까지 다음 목표는 발행되지 않는다.
4. G8에서 하역을 확인하면 HOME으로 복귀한다. 별도 HOME 복귀의 `current_goal.step_id`는 null이며 도착 시 미션은 `completed`가 된다. 주문 한 건의 송신 목표는 3개, 인계는 2개다.

E의 운영 어댑터와 UI 설정 반영은 E 담당이다. A 계약 시험은 `python3 -m pytest -q src/mission_manager/test/test_web_gateway.py`로 실행한다(빌드한 `ros2_ws`에서 실행).


## 공동 웹 시연 순서

위의 공항 SIM 환경과 동일한 ROS 도메인에서 아래 순서로 진행한다. 각 실행 터미널에서 ROS 2 Jazzy 및 워크스페이스 환경을 적용한다.

1. 공항 Gazebo·Nav2를 띄우고 초기 자세를 HOME으로 설정한다. 공항 시뮬레이션 문서의 `verify_airport.py init`으로 시계·센서·TF·Nav2 준비 상태를 확인한다. A와 C가 같은 공항 비용표를 사용하고, D의 Waypoint는 그 비용표를 만든 지도와 일치해야 한다. 재현에 쓰는 13개 지점 비용표는 [PR #24의 원본 기록](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/blob/9751721d79a9fc3baafb358c8534e79e4a068f6f/experiments/airport_sim/results/measurement_inputs.zip) 안의 `cost_snapshot.json`이다.
2. C·D와 A 게이트웨이를 실행한다. E 서버가 A의 `/v1/state`를 읽을 수 있는지 E 서버가 실행되는 PC에서 확인한다. 같은 PC 또는 SSH 터널을 쓰는 경우 `curl -fsS http://127.0.0.1:8765/v1/state`로 조회한다. 새 시연은 새 A 미션 DB로 시작한다.
3. E를 SIM용 어댑터로 띄운 뒤 브라우저에서 S4 수거·G8 전달 주문을 등록한다. 웹에서 계획이 적용되고 아직 출발하지 않은 상태를 확인한 다음 **미션 실행**을 누른다.
4. S4 도착 후 **적재 확인**, G8 도착 후 **하역 확인**을 한 번씩 누른다. 누르기 전에는 각 지점에서 인계 대기가 유지되어야 한다. 마지막 HOME 도착 후 화면에서 미션 완료를 확인한다.
5. 결과는 브라우저의 완료 상태, D 로그의 목표 3개 송신·성공 UUID, E의 인계 기록 2건을 함께 대조한다.

## 2026-11-26 검증 범위

Ubuntu 24.04 ARM64 UTM에서 기존 E FastAPI 앱에 시험용 HTTP 어댑터와 공항 지점 설정을 주입했다. 시험 클라이언트가 웹 페이지에서 사용하는 API로 주문·실행·적재·하역을 요청했다. 실제 A·C·D와 Gazebo Nav2가 S4, G8, HOME 목표 각각을 한 번씩 송신·완료했다. S4와 G8에서는 각 2초간 인계 대기를 확인했고, 같은 이벤트 재전송 후에도 A 파일 DB의 수락 기록은 2건이었다. 마지막 상태는 `completed`였다. 연주님이 운영 중인 웹 서버 배포와 사람이 브라우저 버튼으로 누르는 시연은 후속 연동 범위다.

## 2026-11-30 재검증

PR #25의 코드 커밋 `e5cd612`에서 Jazzy 패키지 5개를 빌드했다. `colcon test-result --verbose --all`은 138건, 오류·실패·건너뜀 0건이었다. 웹 회귀 테스트는 43건이 통과했다. UTM의 시스템에는 `python3-aiohttp`가 설치되어 있지 않아 검증 시 격리된 Python 환경의 aiohttp를 사용했다.

별도의 UTM 공항 Gazebo·Nav2 세션에서 A 게이트웨이에 HTTP 요청을 보내 단일 주문을 확인했다. 실행 승인 전 출발 대기, S4·G8에서 각 2초 인계 대기, 같은 이벤트의 결과 재사용, HOME 도착 후 `completed`를 확인했다. D의 송신과 성공 UUID는 목표별로 일치했고 SQLite에 확정된 인계 기록은 2건이었다.

| 목표 | 송신·성공 UUID |
| --- | --- |
| S4 | `c5925c84ea314b93bb391b902d80dba6` |
| G8 | `0301366bd6484f88b2d7636c7b3d59dc` |
| HOME | `601aa3cd9b984c9a83b91c550d6ea91a` |

공동 시연은 E의 SIM 어댑터가 연결된 브라우저에서 위 절차로 확인한다.

## 가방 이탈 후 재출발 승인 · SIM 전용

[갤럭시 S24 화면 구현 규칙](../../../docs/TEAM_GUIDES/E_TWO_SLOT_UI.md#5-s24-재적재-확인-및-출발-공항-sim)을 참고한다. 브라우저는 E의 `POST /api/mission/resume`을 사용한다. E가 두 필드를 그대로 A의 `POST /v1/resume`에 한 번 전달한다.

- 요청은 `{"mission_id":"…","attempt_id":"…"}`만 받는다. A의 `GET /v1/state`에서 `bag_resume`이 null이면 적용 대상이 아니다. 대상이면 `{"slots":[1],"ready":true}`처럼 누락이 관측된 칸 목록과 현재 승인 가능 여부를 보낸다.
- A가 이 실행에서 정지를 요청한 주행에 한해 확정 적재 칸의 실제 비어 있음이 관측돼야 한다. 신호 미확인만으로 가방 이탈을 확정하지 않는다. 재시작이나 일반 통신 장애에는 이 버튼을 제공하지 않는다.
- 승인 시 두 센서와 원장의 일치, 같은 UUID에 대한 D의 NO_ACTIVE_GOAL과 지연 송신 없음, 조회 요청 후 2초 미만, 서비스와 취소 경로 준비를 다시 검사한다. 이 시간은 SIM 시험 기준이다. D 응답은 물리적 정지 증거가 아니다.
- SQLite에 시도 ID 교체가 반영돼야 200 `{"outcome":"accepted","attempt_id":"새 ID"}`를 반환한다. 기존 실행 루프가 새 UUID로 같은 목적지에 송신한다. 과거 ID는 409 conflict, 준비 미완료는 409 recovery_pending, 잘못된 본문은 422, 저장 오류는 503 unconfirmed다. 응답을 잃으면 상태부터 조회한다. 재출발은 주문·인계 자동 재전송 대상에서 제외한다.

### 선택 실행

격리된 공항 SIM에서 시작한다. 일반 D와 A를 중복 실행하지 않는다. 아래 명령은 저장소 루트 기준이며 터미널마다 Jazzy 환경과 같은 작업공간, LOCALHOST, 실차와 다른 ROS 도메인(0·3 제외), 공항 지도를 사용한다. C는 같은 비용표와 상한 1로 실행한다.

```bash
# Gazebo 시작 전 준비. 공항 SIM과 D 터미널에서 같은 절대경로를 사용한다.
plugin_build="$(mktemp -d)"
cmake -S experiments/airport_sim/owned_follow -B "$plugin_build"
cmake --build "$plugin_build"
export LD_LIBRARY_PATH="$plugin_build${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export MOVEIT_SIM_LEDGER="$(mktemp -d)"
# 위 두 환경변수를 적용한 터미널에서 airport.launch.py를 실행한다.
# D 터미널에도 동일한 MOVEIT_SIM_LEDGER 값을 설정한다(base.xml 공유).

# D 전용 터미널. SIM 취소 요청을 받는 기존 실험 래퍼
python3 experiments/airport_sim/verify_slot_stop.py d --ros-args \
  -p use_sim_time:=true -p wait_for_nav2_before_dispatch:=true \
  -p "waypoints_file:=$PWD/experiments/airport_sim/assets/waypoints.yaml"

# A 전용 터미널. COST와 MISSION_DB는 위 실행 절과 같다.
ros2 run mission_manager mission_web_gateway --sim-bag-stop --cost-snapshot "$COST" \
  --ros-args -p use_sim_time:=true -p "database_path:=$MISSION_DB" \
  -p max_payload_bags:=1 -p monitor_bag_slots:=true -p bag_slot_topic:=/bag_slots
```

E는 RUN_MODE=SIM으로 실행한다. 전용 SIM 도메인에서 단일 모의 발행기가 /bag_slots에 std_msgs/msg/Int8MultiArray를 20Hz로 계속 보낸다. [0,0]으로 출발해 S4 도착 후 [1,0]과 적재 인계를 넣는다. G8 이동 중 [0,0]으로 이탈을 만들고 취소를 확인한다. [1,0] 복원 후 작업자가 재출발을 승인하고 G8 도착 후 [0,0]과 하역 인계를 넣는다. 명령 한 번만 발행하면 1초 후 신호 미확인이 된다. 기본 실행은 SIM 취소 기능이 꺼져 있다. 이 모드로 실차를 구동하지 않는다.

## A의 미하역 알림과 읽기 전용 화면

공항 SIM 게이트웨이에서 두 칸 감시를 켰다면 같은 PC의 `http://127.0.0.1:8765/monitor`를 연다. 포트를 바꿨다면 해당 포트를 쓴다. [두 칸 MOCK](../../../experiments/slot_lab/README.md)에서는 `http://127.0.0.1:8012/lab/monitor`로 들어간다. 화면에는 인계나 주행을 승인하는 버튼이 없다. 기존 E 화면과 별도로 제공한다.

`GET /v1/state`에 아래 두 가지 **선택 필드**가 추가된다. E가 A의 HTTP 어댑터로 연결되면 같은 필드가 `a_state` 안에 전달된다. E 전용 가상 서버와 실차 서버의 지원 여부를 이 응답으로 추정하지 않는다.

| 필드 | 표시하는 값 |
|---|---|
| `bag_slots.observed_after_arrival` | 감시 중 인계 대기에서만 제공한다. 도착 뒤 유효한 두 칸 표본을 받았는지 나타낸다. 실제 인계 가능 여부는 `handoff_ready`와 재승인·준비 상태를 함께 본다. |
| `unloading_alert` | 유효한 지연 알림이 있을 때만 제공한다. `level`은 `staff`(30초 이상) 또는 `control`(60초 이상), `elapsed_sec`는 정수 초, `target_slot`은 1 또는 2다. `mission_id`, `step_id`, `attempt_id`, `waypoint_id`로 대상을 대조하고 `alert_id`로 같은 알림을 식별한다. |

- 타이머는 A의 단조 시계를 사용한다. 배송지 도착 후 두 칸이 모두 배정과 일치하는 첫 센서 관측부터 마지막 유효 표본까지 센다. SIM 배속이나 화면 갱신 횟수에 따라 진행하지 않는다.
- 센서가 끊겨 1초 이상 표본이 비거나, 미확인·역순·다른 칸 변경이 생기거나, 짐을 내리면 이전 대기 시간을 이어 쓰지 않는다. 복구 후에도 새 승인과 표본이 필요하다. 짐을 내리고 직원 확인만 남았을 때는 미하역 안내를 지운다.
- 서버는 같은 미션·단계·시도·수준의 식별자를 SQLite에 한 번만 기록한다. 같은 ID의 응답은 같은 알림을 다시 보여 준다. 조회 횟수만큼 새로 발송하지 않는다. 기록 실패 시 지연 알림을 확정하지 않으며, 자동 인계·출발도 하지 않는다.
- 알림은 화면 표시 전용이다. 휴대폰 푸시, 소리, 원격 메시지 전송은 없다. 통신 오류 시 마지막 알림을 현재 지시로 사용하지 않는다. 30초와 60초는 MOCK·SIM 검토값이다.
