# web_control — E 웹 관제 (FastAPI·SQLite)

**S24 현장 화면 작업 전** [두 칸 화면 가이드 §5](../docs/TEAM_GUIDES/E_TWO_SLOT_UI.md#5-s24-재적재-확인-및-출발-공항-sim)를 먼저 읽는다. 가방 이탈 후 재출발은 전용 API를 한 번만 호출한다.

### 휴대폰에서 운반 요청부터 인수까지

기본 두 칸 MOCK과 `--sim-bag-stop` 공항 SIM에서는 PC의 출발 버튼을 누를 일이 없다.

1. 직원이 `/kiosk`에서 수거지와 전달지를 등록한다. 휴대폰 `/handoff`에서도 바로 요청할 수 있다. 첫 주문은 A가 계획과 두 칸 상태, 주행 준비를 확인한 뒤 수거지로 배차한다.
2. 수거지에 도착하면 휴대폰에 표시된 주문과 칸을 확인하고 짐을 넣는다. 해당 칸이 감지되고 다른 칸의 상태도 일치할 때 **적재 확인**을 누른다. 전달지에서는 짐을 꺼내 건넨 뒤 **짐 인수 확인**을 누른다. 감지만으로 다음 목표를 보내지 않는다.
3. 이동 중 추가 주문을 넣어도 진행 중인 목표는 유지된다. C가 남은 순서를 다시 계산하고 A가 인계 뒤 새 순서를 적용한다. MOCK은 지점 간 직선거리, 공항 SIM은 Nav2 계획 비용표를 사용한다. 모든 전달이 끝나면 HOME으로 복귀한다.
4. 관제 `/`에서는 현재 위치·진행 중인 작업·다음 목적지·각 칸과 알림을 본다. **운행 정지**를 누르면 다음 배차와 인계가 잠긴다. SIM은 기존 목표 취소를 요청하고 종료를 확인한다. 요청 직후에는 결과가 미확인일 수 있다. 현장과 화면을 확인하고 **정지 해제 및 운행 재개**를 누른다. 별도의 가방 이탈이나 재시작 복구는 그대로 남는다.

같은 구간에 짐이 두 개라면 첫 접수 후 **추가 접수**로 같은 수거지와 전달지를 선택한다. 진행 중인 운반 번호를 확인하고 새 짐일 때만 **별도 수하물 추가 접수**를 누른다. 운반 현황에서 현재 처리 중인 번호와 배정 칸을 대조할 수 있다. 휴대폰은 같은 지점의 다음 인계와 다른 지점으로의 출발을 구분한다. 적재 예정 칸은 휴대폰 인계가 수락된 뒤 배정이 확정된다.

추가 접수 직후 다음 순서가 미확정이면 관제 지도는 현재 구간까지만 표시한다. 정지 요청 결과를 받지 못하면 상단에 안내가 남는다. 현장에서 먼저 로봇 상태를 확인한다. 대기 중 **배차 일시 정지**를 누르면 새 운반이 접수돼도 재개 전에는 출발하지 않는다.

이 화면 분리는 인증이나 실물 비상정지 기능을 제공하지 않는다. 격리한 시연용 서버에서 사용한다. `origin`은 접수 화면 표시용이다. 접수 결과를 받지 못하면 같은 요청 ID로 확인한다.

공항 지도 13지점과 가상 적재함 두 칸을 쓰는 예시다. 웹 의존성을 설치한 가상환경에서 저장소 루트 기준으로 실행한다.

```bash
assets="$PWD/experiments/airport_sim/assets"
cd web_control
RUN_MODE=MOCK NAV_MODE=MOCK MOCK_BAG_SLOTS=1 MOCK_SPEED=10 MOCK_NEXT_MISSION_AFTER_SEC=8 \
  WAYPOINTS_FILE="$assets/waypoints.yaml" MAP_FILE="$assets/airport.yaml" DB_PATH="$(mktemp -d)/web.db" \
  python -m uvicorn app.main:app --host 127.0.0.1 --port 8002
```

이 예시는 같은 PC에서 브라우저 세 창으로 확인한다. MOCK 센서는 도착 뒤 적재·하역을 모의하지만 인계 확인은 사람이 누른다. `MOCK_NEXT_MISSION_AFTER_SEC`을 지정하면 HOME 복귀 후 적재함이 비고 복구·인계 대기가 없는 상태가 지정 시간 동안 유지돼야 새 운행이 열린다. 기본값은 자동 전환 꺼짐이다. 새 운행은 첫 주문을 기다린다. 지도 위 MOCK 위치는 표시용 예상 경로와 진행률로 그린다. SIM·실차 위치로 해석하지 않는다.

### 직원용 키오스크 시연

MOCK·SIM에서 같은 서버의 `/kiosk`를 열면 직원이 수거 지점과 전달 지점을 고르고 운반 현황을 조회할 수 있다. 자동 배차 모드에서 인계는 휴대폰(`/handoff`)에서 확인한다. 운행 중 접수된 추가 주문은 A의 재계획 정책을 따른다.

응답을 받지 못했다면 같은 탭에서 **등록됐는지 확인하기**를 누른다. 새로고침해도 같은 요청 ID를 사용한다. 연결이 끊기면 등록 버튼이 잠긴다. 로그인 기능이 없는 내부 시연용으로, 실차 접속이나 실행 권한을 제공하지 않는다.

### 웹 관제와 기록

E 가이드([E_WEB_DASHBOARD.md](../docs/TEAM_GUIDES/E_WEB_DASHBOARD.md)) 1·2번 범위와 최소 관제 화면.

- **Job 요청과 인계 요청을 분리**해 각각 E가 ID(`request_id`, `event_id`)를 발급하고 **전송 전에 SQLite에 기록**한다.
- A의 결과를 `ACCEPTED` / `REJECTED` / `CONFLICT` / `UNCONFIRMED`(응답 미확인) / `RECOVERY_PENDING`(A 복구 확인 대기)로 구분해 기록한다.
- A 상태와 E 기록이 어긋나면 같은 ID로 다시 보내 A의 결과로 맞춘다 (자동 동기화).
- 재전송은 **같은 ID**를 사용한다. 서버 재시작 시 `PENDING_SEND`·`UNCONFIRMED` 기록을 복구한다. `RECOVERY_PENDING`은 같은 미션의 A 상태에 `recovery_required: false`가 확인돼야 기존 ID로 재전송한다. 보류된 인계에 `handoff_requires_run=true`가 남으면 관제 재승인까지 그 인계와 뒤따르는 같은 미션의 자동 재전송을 보류한다. 이미 발급한 영수증은 원래 ID로 조회한다. 보류 기록의 수동 재전송에도 같은 확인을 적용하며 SIM에서는 앞서 접수된 미확정 요청을 먼저 처리한다.
- A가 재시작 후 복구 확인 중(`RecoveryPending`)이면 새 인계는 처리되지 않으므로 `RECOVERY_PENDING`으로 두고, 복구 후 같은 ID로 재전송한다 ([mission_manager README](../ros2_ws/src/mission_manager/README.md) "D·E 복구 연동 경계" 3번).
- 화면의 미션·Job·TaskStep 상태는 **A가 준 값만** 표시한다. E의 기록으로 상태를 확정하지 않는다 (INTERFACES §5.3, §11.4).

관제 화면은 주문 등록 시 `intent_id`를 한 번 생성한다. 응답이 끊기면 같은 탭에서 새로고침해도 **같은 요청 확인**으로 기존 기록을 조회한다. 동일 ID의 지점 변경은 409로 거절한다. 같은 구간에 다른 가방을 보내려면 **새 주문 작성**을 누른 뒤 등록한다. API에서 ID를 생략하면 호출마다 새 주문을 만든다.

자동 복구는 주문과 인계를 접수 시각 순서로 재전송한다. 저장 시각이 같으면 주문을 먼저 전송한다. 예를 들어 G8에서 추가 주문을 먼저 접수하고 마지막 하역을 확인했다면, SIM에서 추가 주문 결과가 미확인인 동안 같은 미션의 뒤쪽 재전송을 보류한다. 그래야 마지막 하역이 먼저 처리되어 추가 주문이 거절되는 일을 막을 수 있다. 운행은 별도 승인이 필요하다. 잘못된 인계 응답도 결과 미확인으로 기록하고 같은 이벤트 ID로 확인한다.

### 브라우저에서 주문 접수 응답 유실 재현

[공항 SIM 실행 안내](../ros2_ws/src/mission_manager/WEB_SIM.md)에 따라 격리된 로컬 Gazebo에서 HOME 초기화 후 A·C·D와 E를 띄운다. A·E에는 빈 DB를 쓰고, A와 C의 적재 상한은 1개로 설정한다. 적외선 센서 없는 단일 주문 시나리오다. Playwright를 설치한 별도 Python 환경에서 저장소 루트 기준으로 실행한다.

```bash
python -m playwright install chromium
python experiments/airport_sim/verify_browser_order.py --port 8000
```

실행기는 첫 화면 설정 요청에 503 응답을 한 번 주고 자동 복구를 기다린다. S4→G8 주문이 접수된 직후 브라우저 응답을 끊고 새로고침한 뒤 같은 요청을 다시 확인한다. A와 E에 각각 주문 1건이 기록되면 웹 실시간 연결을 한 차례 끊는다. 새 상태를 받을 때까지 실행 버튼이 잠기는지 확인한 뒤 운행을 승인하고 S4에서 적재, G8에서 하역을 한 번씩 확인한다. 인계 2건이 수락되고 미션이 완료되면 통과한다. D 로그에서는 `[SEND]`의 지점이 S4, G8, HOME 순서이고 세 UUID 각각에 `[RESULT] ... SUCCEEDED`가 한 번씩 있는지 확인할 수 있다.

같은 실행 중 HOME 복귀 복구까지 점검하려면 D 로그에 `[SEND] … → waypoint HOME`과 같은 UUID의 `[ACCEPTED]`가 나온 뒤, 이 시험에서 띄운 A 게이트웨이와 E 서버를 종료하고 **각자 쓰던 DB·포트로** 다시 실행한다. D와 Nav2를 유지하면 추가 승인 없이 기존 HOME 도착을 확인하고 미션이 완료되어야 한다. 주문 1건, 수락된 인계 2건, HOME 송신 1회가 통과 기준이다.

별도 빈 DB로 같은 주문을 재현해 HOME 수락 직후 **D도 재시작**하면, D는 기존 목표의 실행 기록을 잃는다. 이때는 관제에서 복구 대기를 유지하고 실행 버튼을 잠가야 한다. D가 `UNKNOWN`을 반환하는 동안 새 HOME 송신과 새 인계는 없어야 한다. 이 경우에는 화면과 D 로그로 보류를 확인한다. 위 브라우저 실행기는 정상 완료를 기다리는 용도다.

## SIM 연결 (A HTTP/JSON 게이트웨이, 공항 다중 주문)

계약: [WEB_SIM.md](../ros2_ws/src/mission_manager/WEB_SIM.md) (PR #25 "A↔E 연결 계약"). 주문을 한 건씩 여러 번 등록할 수 있다. 첫 주문 출발 후에도 **작업 요청**으로 새 주문을 추가한다. 자세한 순서와 통과 기준은 위 문서의 공항 웹 다중 주문 재현 절을 따른다.

```
브라우저 ─(기존 E 주소·WebSocket)─▶ E FastAPI ─HTTP/JSON─▶ A 게이트웨이 127.0.0.1:8765 ─▶ C·D·Nav2
```

| E 동작 | E → A | E 처리 |
|---|---|---|
| 화면 갱신 | `GET /v1/state` | `a_state`에 그대로 넣음 |
| 주문 등록 | `POST /v1/jobs` `{mission_id, job_id, pickup, dropoff}` | 처음 보내기 전에 `/v1/state`의 `mission_id`를 읽어 기록에 저장, 재전송에도 같은 값 |
| 관제 정지 | `POST /v1/hold` `{mission_id}` | E의 `POST /api/mission/hold`에서 전달 |
| 관제 정지 해제 | `POST /v1/release` `{mission_id, hold_id}` | 최신 정지 건에 한해 E의 `POST /api/mission/release`에서 전달 |
| 수동 실행·복구 | `POST /v1/run` `{mission_id}` | A가 허용 여부 결정 |
| 재적재 후 출발 | `POST /v1/resume` `{mission_id, attempt_id}` | `POST /api/mission/resume`에서 전달. 자동 재전송 금지 |
| 적재·하역 확인 | `POST /v1/handoffs` `{mission_id, step_id, event_id}` | 끊기면 같은 세 ID로 재전송 |

- 주문·인계 응답: 409 `conflict` → `CONFLICT`, 409 `recovery_pending` → `RECOVERY_PENDING`, 422 → `REJECTED`, 503·5xx·시간 초과·연결 끊김 → `UNCONFIRMED`(같은 요청 재전송)
- 결과 미확인(`UNCONFIRMED`) 주문·인계는 A가 다시 응답하면 자동 동기화(`AUTO_SYNC`, 2초 간격)로 같은 ID를 재전송한다. 화면의 재전송 버튼으로 바로 보낼 수도 있다. 복구 대기는 A 복구가 끝난 뒤 재전송
- 시작 지점·비용표 버전은 **A가 정한다** (E가 보내지 않음, 화면은 `a_state.cost_revision` 표시)
- 주문 수락은 응답의 `mission_id`와 `job_id`가 요청과 일치할 때 확정한다. 깨지거나 다른 주문을 가리키는 응답은 결과 미확인으로 남겨 같은 ID로 다시 확인한다.
- "duplicate" 같은 문구만 보고 접수 성공으로 처리하지 않는다 (MOCK 전용 해석은 SIM에서 끔)
- 지점: 공항 SIM 원본 `experiments/airport_sim/assets/waypoints.yaml`(A·C·D 공용, main)을 그대로 읽는다. 수거는 `S1~S4`, 전달은 `G1~G8`만 고를 수 있고 기본 선택은 **S4 → G8**
- 인계 대기 단계가 PICKUP이면 **적재 확인**, DROPOFF면 **하역 확인** 버튼. HOME 복귀(`current_goal.step_id = null`) → 완료
- A가 응답하지 않으면 마지막으로 받은 A 상태를 흐리게 보여 주고 시각을 표시한다. 인계 버튼은 그대로 누를 수 있으며, 기록은 `UNCONFIRMED`로 남았다가 A가 돌아오면 같은 ID로 자동 재전송된다(판단은 A가 함)
- A가 `recovery_required`이면 인계 버튼을 숨기고 실행 버튼을 끈다("복구 확인 중"). A가 D에 기존 목표를 조회해 도착이 확인되면 `recovery_required=false`, `waiting_confirmation=true`로 돌아오고, 화면에 인계 버튼이 다시 나온다. 운영자는 **실행을 다시 요청한 뒤** 인계를 누른다(WEB_SIM.md "G8 하역 대기에서 A 재시작"). E는 따로 복구 조회를 하지 않는다. 복구 중 보낸 인계(`RECOVERY_PENDING`)는 복구가 풀린 뒤 같은 ID로 한 번만 재전송된다
- 복구 원인을 재시작으로 단정하지 않는다(SIM에서 Nav2 목표 중단으로도 발생). 적재·하역이 모두 끝났는지 함께 표시한다
- "현재 미션"의 비용표 버전(64자)은 앞 20자만 보이고 마우스를 올리면 전체가 보인다. 완료 뒤 실행 칸은 "종료 (미션 완료)"
- 화면 오른쪽 위에 접속 주소와 미션 ID 앞 8자리를 표시한다(다른 서버·예전 화면과 혼동 방지)
- 인계 기록에 **어떤 인계인지(적재 @ S4 / 하역 @ G8)와 주문 구간(S4 → G8)** 을 함께 표시한다. 인계 대기 상자에도 주문 구간을 보여 준다. 이전 미션 기록은 흐리게 표시한다
- 지도 위 남은 계획은 지점을 직선으로 잇지 않고, **같은 지도(PGM)로 격자 A\*를 돌려 벽과 지도 밖을 피한 예상 경로**로 그린다(0.1 m 격자, 벽에서 0.35 m 띄움). 표시 전용이며 Nav2 실제 경로와 다를 수 있다. 공항 SIM 지점 156쌍 모두 경로를 찾는 것을 확인했다
- 지도 패널: 공항 SIM 원본 지도 `experiments/airport_sim/assets/airport.yaml`·`.pgm`(Nav2와 같은 파일)을 배경으로 그리고 그 위에 지점·남은 계획을 표시 (표시 전용)

### 실행 (A 게이트웨이와 같은 PC)

A·C·D·Gazebo 준비와 게이트웨이 실행은 WEB_SIM.md와 [공항 SIM README](../experiments/airport_sim/README.md)를 따른다. A 게이트웨이가 `127.0.0.1:8765`에서 받고 있으면:

```bash
cd web_control && . .venv/bin/activate && pip install -r requirements.txt
env -u PYTHONPATH RUN_MODE=SIM DB_PATH=/tmp/web_control_sim.db uvicorn app.main:app --host 0.0.0.0 --port 8000
```

- 게이트웨이가 다른 주소면 `A_GATEWAY_URL=http://127.0.0.1:<포트>` (E 서버 PC에서 본 주소. 다른 PC면 SSH 터널)
- 새 미션은 새 `DB_PATH`로 시작한다 (A의 `MISSION_DB`와 같은 원칙)

**확인 범위**
- 가짜 게이트웨이(`tests/test_sim_gateway.py`의 `FakeGateway`, PR #25 `web_gateway.py` `54528af`의 HTTP·복구 규칙을 흉내 냄)로 단위 테스트, 브라우저 클릭 시험(정상 주문, G8 하역 대기 중 A 재시작 → D 확인 → 재실행 → 하역 → `completed`)
- **SIM (VM 2코어, 2026-11-26~27, PR #25 `e5cd612` + 공항 SIM `9751721` + C + D + Gazebo):** 브라우저로 S4 → G8 → HOME `completed`. 연결 계약 점검 85개(거부·충돌·동시 요청·응답 유실 재전송·A/C/D/E 재시작) 기대대로, 같은 요청이 두 번 반영된 경우 없음. 정상 주행 completed 27/36(실패는 모두 VM 과부하로 인한 Nav2 경로 계산 시간 초과)
- PR #25·#30 통합 시 G8 하역 대기에서 A를 재시작하고 D의 도착 확인과 재승인 후 HOME 복귀를 확인했다.

## 센서 없는 기존 수동 호출 재현 (MOCK, A 테스트 대역)

아래 명령은 작성 시 실제로 실행해 확인했다. 출력의 ID·시각은 실행마다 다르다.

### 1. 서버 실행

```bash
cd web_control
python3 -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt
env -u PYTHONPATH MOCK_BAG_SLOTS=0 DB_PATH=/tmp/web_control_demo.db uvicorn app.main:app --host 0.0.0.0 --port 8000
```

- 브라우저: `http://localhost:8000` (다른 PC에서는 `http://<서버 IP>:8000`)
- `env -u PYTHONPATH`: ROS2를 `source`한 터미널에서도 venv 패키지만 쓰게 한다 (아래 "테스트" 주의 참고)
- 새 DB로 시작하려면 `DB_PATH` 파일을 지우고 다시 실행한다
- 아래 curl은 서버를 띄운 터미널과 **다른 터미널**에서 실행한다

### 2. 주문(Job) 1건 등록

화면: 왼쪽 아래 "물류 작업"에서 수거·전달 지점을 고르고 **작업 요청** → **미션 실행 요청**.
주문이 등록되면 A가 계획을 승인하지만, **미션 실행 요청이 허용되기 전에는 출발하지 않는다** (INTERFACES §11.1, §4.6).
실행이 허용된 뒤 추가한 주문은 다시 실행 요청 없이 현재 단계 인계 후 재계획에 반영된다.

curl:

```bash
curl -s -X POST localhost:8000/api/job-requests -H 'Content-Type: application/json' -d '{"pickup":"PICKUP_1","dropoff":"DROP_1"}'
```

```json
{"request_id":"req-0e109d77f586","pickup":"PICKUP_1","dropoff":"DROP_1","status":"ACCEPTED","job_id":"JOB-0E109D77","mission_id":"MISSION-MOCK-AB8805F648834D45B72B92B7D74B8944", ...}
```

미션 실행 요청 (`MID`는 `/api/state`에서 읽는다):

```bash
MID=$(curl -s localhost:8000/api/state | python3 -c 'import sys,json;print(json.load(sys.stdin)["a_state"]["mission_id"])')
curl -s -X POST localhost:8000/api/mission/run -H 'Content-Type: application/json' -d "{\"mission_id\":\"$MID\"}"
```

```json
{"mission_id":"MISSION-MOCK-AB8805F648834D45B72B92B7D74B8944","outcome":"accepted","reason":""}
```

- 등록된 작업이 없거나, 완료된 미션이거나, A가 복구 확인 중이거나, 준비 상태가 정상이 아니면 `"outcome":"rejected"`와 사유가 온다.
  응답을 받지 못하면(504) 같은 요청을 다시 보낸다. 이미 허용된 미션에 다시 보내도 `accepted`다.
- SIM에서는 E가 A의 `POST /v1/run`을 호출한다.
- E는 주문 1건을 A의 `TaskStep` 두 개로 보낸다: `<job_id>-PICKUP`(수거)과 `<job_id>-DROPOFF`(전달, 수거가 선행 조건).
  A `register_jobs(steps, start_waypoint_id, cost_revision)`과 같은 모양이다.
- 지점은 `config/waypoints.json`의 `HOME`, `PICKUP_1`, `DROP_1` (D 공용 지점 파일 `ros2_ws/src/amr_navigation/config/waypoints.yaml`(main 반영)의 tb3_sandbox 좌표를 화면 표시용으로 복사, P-014).
- `start_waypoint_id`·`cost_revision`은 환경변수 `START_WAYPOINT`(기본 `HOME`)·`COST_REVISION`(기본 `mock-table`)로 준다. 누가 정할지는 A와 합의 전.
- MOCK 미션 ID는 `MISSION-MOCK-<run_id>`이며 `run_id`는 서버 실행마다 새로 만든 전체 UUID(16진수 32자리)다. 같은 DB로
  같은 초에 재시작해도 이전 인계 기록과 겹치지 않게 하기 위함이다. 그래서 아래 명령은 ID를 직접 쓰지 않고 `/api/state`에서 읽는다.

### 3. 인계 요청 1건 보내고 확인

로봇이 수거 지점에 도착해 A가 인계 대기가 될 때까지 기다린다 (MOCK에서 수 초). 현재 미션·목표 단계를 셸 변수로 읽는다.

```bash
read MID STEP WAIT < <(curl -s localhost:8000/api/state | python3 -c 'import sys,json;a=json.load(sys.stdin)["a_state"];g=a["current_goal"] or {};print(a["mission_id"],g.get("step_id"),a["waiting_confirmation"])'); echo $MID $STEP $WAIT
```

```text
MISSION-MOCK-AB8805F648834D45B72B92B7D74B8944 JOB-0E109D77-PICKUP True
```

`WAIT`가 `True`이면 인계를 보낸다. `False`이면 몇 초 뒤 위 명령을 다시 실행한다.

```bash
curl -s -X POST localhost:8000/api/handoffs -H 'Content-Type: application/json' -d "{\"mission_id\":\"$MID\",\"step_id\":\"$STEP\"}"
```

```json
{"event_id":"evt-04e2a36aa6e3","mission_id":"MISSION-MOCK-AB8805F648834D45B72B92B7D74B8944","step_id":"JOB-0E109D77-PICKUP","status":"ACCEPTED","attempts":1, ...}
```

`curl -s localhost:8000/api/handoffs`로 E가 기록한 인계 이력을 확인한다. 화면에서는 오른쪽 위 "현재 미션"의 **인계 완료** 버튼과 오른쪽 아래 "E 발신 기록" 표로 같은 흐름을 볼 수 있다.

### 4. 응답 유실 → 같은 event_id 재전송 → 1회만 반영

전달 지점에서 인계 대기가 되면(3번의 `read` 명령을 다시 실행해 `STEP`이 `...-DROPOFF`, `WAIT`가 `True`인지 확인):

```bash
curl -s -X POST localhost:8000/api/mock/faults -H 'Content-Type: application/json' -d '{"drop_next_ack":true}'
EID=$(curl -s -X POST localhost:8000/api/handoffs -H 'Content-Type: application/json' -d "{\"mission_id\":\"$MID\",\"step_id\":\"$STEP\"}" | python3 -c 'import sys,json;r=json.load(sys.stdin);print(r["status"],file=sys.stderr);print(r["event_id"])'); echo $EID
```

```text
UNCONFIRMED
evt-2b1f30c67c01
```

A 테스트 대역은 인계를 처리했지만 응답이 사라진 상태다(`last_error`: `[MOCK] 응답 유실 (A는 이미 처리함)`).
A 상태에서는 이 단계가 이미 완료로 보이므로, E가 **자동 동기화**로 같은 event_id를 다시 보내 A의 결과를 받아온다 (E 가이드 2, 1초 안팎):

```bash
sleep 1; curl -s localhost:8000/api/handoffs | python3 -c 'import sys,json;r=json.load(sys.stdin)[0];print(r["event_id"],r["status"],r["attempts"])'
```

```text
evt-2b1f30c67c01 ACCEPTED 2
```

- 같은 단계로 **새 인계를 누르면 409**로 막힌다 (새 event_id로 중복 반영되는 것을 방지)
- 작업자가 직접 **같은 event_id로 재전송**해도 된다. 이미 결과가 있으면 다시 보내지 않고 그 결과를 돌려준다:

```bash
curl -s -X POST localhost:8000/api/handoffs/$EID/retry
```

```json
{"event_id":"evt-2b1f30c67c01", ..., "status":"ACCEPTED","attempts":2,"last_error":null}
```

자동 동기화는 A 상태와 E 기록이 어긋날 때만 보낸다: E는 결과 미확인인데 A는 그 단계를 완료했거나 그 Job을 등록함,
또는 E는 복구 대기인데 A 복구가 끝남. A가 처리하지 않은 미확인 기록(`timeout_next`)은 자동으로 보내지 않고 작업자 재전송을 기다린다.
끄려면 `AUTO_SYNC=0`.

이 예시의 전달 지점(`DROP_1`)은 HOME이 아니므로, 인계 후 A 상태는 `returning_home` → HOME 복귀 목표(`step_id` 없음, 물품 인계 아님) → `completed`가 된다.

A 테스트 대역은 같은 event_id의 첫 결과를 다시 돌려줄 뿐 단계 완료를 다시 반영하지 않는다. 반영 횟수는 자동 테스트
`test_ack_lost_then_retry_with_same_event_applies_once`에서 `handoff_accept_count == 1`로 확인한다.

같은 event_id 전송이 겹쳐(예: 재전송 중 이전 전송의 타임아웃이 늦게 도착) 결과가 엇갈려도, 먼저 저장된 최종 결과
(`ACCEPTED` 등)는 `UNCONFIRMED`로 덮어써지지 않는다 (`test_late_timeout_does_not_overwrite_accepted_handoff`).

## 실행 (MOCK) — 설정

```bash
cd web_control
python3 -m venv .venv && source .venv/bin/activate   # Python 3.12 권장
pip install -r requirements.txt
uvicorn app.main:app --host 0.0.0.0 --port 8000
# 브라우저 http://localhost:8000
```

| 환경변수 | 기본값 | 설명 |
|---|---|---|
| `RUN_MODE` | `MOCK` | `MOCK` 또는 `SIM`(A HTTP 게이트웨이, 위 "SIM 연결"). REAL은 미구현 |
| `DB_PATH` | `web_control/data/web_control.db` | SQLite 경로 (`*.db`는 git 제외) |
| `MOCK_SPEED` | `4` | MOCK 로봇 이동 배속 |
| `START_WAYPOINT` | `HOME` | MOCK `register_jobs`의 `start_waypoint_id` (SIM은 A가 정함) |
| `AUTO_SYNC` | `1` | A 상태와 어긋난 발신 기록을 같은 ID로 자동 재전송 (`0`이면 끔) |
| `COST_REVISION` | `mock-table` | MOCK `register_jobs`의 `cost_revision` (SIM은 A가 정함) |
| `A_GATEWAY_URL` | `http://127.0.0.1:8765` | SIM: A 게이트웨이 주소 |
| `A_TIMEOUT` | `3` | SIM: A 응답 대기 초 |
| `WAYPOINTS_FILE` | MOCK `config/waypoints.json` / SIM `../experiments/airport_sim/assets/waypoints.yaml` | 지점 파일 (.json/.yaml) |
| `MOCK_BAG_SLOTS` | `1` | MOCK 적재함 센서 흉내 (`0`이면 끔) |
| `NAV_MODE` · `NAV_A_URL` · `NAV_TIMEOUT` | `AUTO` · 없음 · `3` | 무적재 이동 연결 방식, A 주소, 응답 대기 초 ([NAVIGATE.md](NAVIGATE.md)) |
| `NAV_MAP_FILE` · `NAV_MAP_REVISION` · `NAV_STOPS_FILE` | [navigation.py](app/navigation.py) 참고 | 무적재 화면 배경 지도, 지도 버전, 지점 표시 좌표. 지도 버전이 A와 다르면 현재 지점 이름을 표시하지 않는다 |
| `MAP_FILE` | SIM `../experiments/airport_sim/assets/airport.yaml` / MOCK 없음 | 화면 배경 지도 (Nav2 yaml+pgm, `""`이면 끔) |

MOCK에서는 [A 테스트 대역](app/mock_mission.py)이 A 역할을 한다. A 코드(main `92ce3eb`의 `mission_manager`)에 맞춘 범위:

- 문서 기준(A 코드 미구현): 미션 실행 요청이 허용되기 전에는 `claim_next_goal()`이 목표를 넘기지 않음
- 주문 등록 `register_jobs(steps, start_waypoint_id, cost_revision)`, 입력 오류(중복 job/step, 수거 없는 전달, 시작·비용표 없음, 완료 후 등록) 메시지
- 운행 중 등록 → 계획 `deferred` → 현재 단계 인계 수락 후 적용, 목표 선점 `claim_next_goal()`, HOME 복귀 목표(`step_id` 없음)
- 인계 `handoff(event_id, mission_id, step_id)`의 accepted/rejected/conflict와 같은 키 재전송 시 같은 결과, 빈 ID 거절
- 상태 값: `mission_status`(idle/active/returning_home/completed/recovery_required), `step_status`(pending/executing/waiting_confirmation/completed),
  `job_status`(pending/active/completed), `plan_status`(idle/applied/deferred/…)

방문 순서는 등록 순서 그대로이며(C 미연동, A 테스트의 mock optimizer와 같음) 로봇 이동은 시간 경과로 흉내만 낸다. **운영 코드가 아니다.**
`tests/test_a_parity.py`가 같은 시나리오를 실제 A 코드와 이 대역에 실행해 매 단계 결과·상태가 같은지 비교한다.
(A 코드에 아직 없는 실행 허용 단계는 대조할 때 허용된 상태로 둔다.)

화면 오른쪽 아래 **MOCK 결함 주입** 버튼으로 "다음 응답 유실", "다음 요청 타임아웃", "A 재시작(복구 대기)"을 걸어 재전송 흐름을 직접 볼 수 있다.

## 테스트

```bash
cd web_control
env -u PYTHONPATH python3 -m pytest -q tests
```

> **주의:** ROS2를 `source`한 터미널(`~/.bashrc`에서 source 포함)에서는 `/opt/ros/jazzy`의 `PYTHONPATH`가 venv 안에도 남아
> `launch_testing` pytest 플러그인이 자동으로 로드되고 `ModuleNotFoundError: No module named 'lark'`로 실패한다.
> `env -u PYTHONPATH`를 붙이거나 `unset PYTHONPATH` 후 실행한다.

이 경우 `test_a_parity.py`는 A 코드를 찾지 못해 **건너뛴다(skipped)**. A 대조까지 돌리려면 워크스페이스를 빌드·source하고 venv를 켠 뒤 실행한다:

```bash
source /opt/ros/jazzy/setup.bash && source ../ros2_ws/install/setup.bash && source .venv/bin/activate
python3 -m pytest -q tests      # lark 오류가 나면: pip install lark
```

| 테스트 | 검증 내용 |
|---|---|
| `test_ack_lost_then_retry_with_same_event_applies_once` | 응답 유실 → 같은 event_id 재전송 → 완료 전이 1회 |
| `test_timeout_without_processing_then_retry` | A 미처리 타임아웃 → 재전송 → 수락 |
| `test_same_event_id_on_different_step_is_conflict` | 동일 키·다른 단계 → CONFLICT |
| `test_restart_recovers_unconfirmed_handoff` | E 재시작 후 미확인 인계 자동 재전송 |
| `test_restart_recovers_record_saved_before_send` | 전송 직전 종료(PENDING_SEND) 복구 |
| `test_new_press_while_unconfirmed_is_blocked` / `..._after_accept_is_blocked` | 결과 모름·수락 후 새 이벤트 발급 차단 (중복 반영 방지) |
| `test_handoff_for_step_not_waiting_is_rejected_and_new_event_allowed` | 도착 전 거부 → 실제 인계 후 새 이벤트 |
| `test_a_unreachable_is_unconfirmed_not_failed` | 통신 오류는 실패가 아니라 미확인 |
| `test_job_ack_lost_then_retry_registers_once` | Job 요청 응답 유실 → 같은 request_id 재전송 → A가 `duplicate`로 거절 → 이미 등록된 것으로 `ACCEPTED`, 등록 1회 |
| `test_job_request_is_recorded_and_registered_as_step_pair` | 주문 1건 = A `TaskStep` 수거·전달 2개(전달의 선행 조건 = 수거) |
| `test_new_job_during_mission_is_deferred_until_handoff` | 운행 중 주문 → A 계획 `deferred` → 현재 단계 인계 후 적용 |
| `test_a_input_error_is_rejected_not_retried` | A 입력 오류(ValueError)는 `REJECTED`로 기록, 재전송 대상 아님 |
| `test_empty_ids_are_refused_by_e_before_sending` | 빈 mission_id·step_id 인계는 E가 422로 막음 (A도 거절) |
| `test_last_dropoff_away_from_home_shows_home_return_then_completed` | 마지막 하역이 HOME이 아니면 `returning_home` → HOME 복귀 목표 → `completed`, 완료 후 주문은 거절 |
| `test_registered_jobs_do_not_move_until_run_is_allowed` | 작업 등록만으로는 출발하지 않고, 미션 실행 허용 후 첫 목표가 나감 |
| `test_run_without_jobs_is_rejected` / `test_run_is_rejected_when_not_ready_then_allowed` | 작업 없음·준비 상태 이상이면 실행 거부 |
| `test_repeated_run_request_returns_same_result` | 실행 요청 응답 유실(504) 후 다시 요청 → 같은 결과 |
| `test_run_for_other_mission_or_empty_id` | 다른 미션은 거부, 빈 ID는 E가 422 |
| `test_jobs_added_while_running_continue_without_new_run` | 실행 중 추가 주문은 다시 실행 요청 없이 이어짐 |
| `test_sync_resends_unconfirmed_when_a_already_completed_the_step` | E 미확인·A 완료 → 같은 event_id 자동 재전송으로 `ACCEPTED`, 반영 1회, 맞춘 뒤 재전송 없음 |
| `test_sync_leaves_unprocessed_unconfirmed_alone` | A가 처리하지 않은 미확인 기록은 자동으로 보내지 않음 |
| `test_sync_resends_recovery_pending_after_a_recovers` | A 복구가 끝나면 `RECOVERY_PENDING` 기록을 같은 ID로 자동 재전송 |
| `test_sync_settles_unconfirmed_job_already_registered_in_a` | Job 요청 미확인·A에는 등록됨 → 자동 재전송으로 `ACCEPTED`, 등록 1회 |
| `test_mock_matches_real_a` (3개 시나리오) | **실제 A 코드**(`PersistentMission` + `node.py` 상태 함수)와 MOCK 대역에 같은 순서를 실행해 결과·상태 비교. ROS2 source 시에만 실행 |
| `test_late_timeout_does_not_overwrite_accepted_handoff` | 겹친 전송에서 늦게 끝난 타임아웃·통신 오류가 저장된 `ACCEPTED` 인계를 덮어쓰지 않음 |
| `test_late_timeout_does_not_overwrite_accepted_job` | 같은 경우 Job 요청의 `ACCEPTED`·`job_id`를 덮어쓰지 않음 |
| `test_open_record_still_becomes_unconfirmed` | 아직 결과가 없는 기록은 정상적으로 `UNCONFIRMED`가 됨 |
| `test_mock_restart_with_same_db_gets_new_ids_and_new_handoff_is_not_blocked` | 같은 DB로 MOCK 재시작 시 새 미션·단계 ID가 이전 기록과 겹치지 않고, 새 인계가 409 없이 수락됨 |
| `test_restart_in_same_second_with_same_uuid_prefix_is_not_blocked` | 같은 DB로 같은 초에 재시작하고 UUID 앞 두 자리가 겹쳐도 미션 ID가 달라 새 인계가 409 없이 수락됨 (실행 ID = 전체 UUID) |
| `test_restart_recovers_unconfirmed_job_request` | 재시작 후 미확인 Job 요청 복구 |
| `test_state_view_comes_from_a` | 화면 상태는 A 값 |
| `test_new_handoff_during_a_recovery_is_recovery_pending` | A 복구 확인 중 새 인계 → `RECOVERY_PENDING`, 복구 후 같은 ID 재전송 → 1회 수락 |
| `test_known_event_replays_result_during_a_recovery` | 이미 처리된 이벤트는 A 복구 중에도 저장된 결과 재사용 |
| `test_e_restart_resends_recovery_pending` | E 재시작 시 `RECOVERY_PENDING` 기록도 같은 ID로 복구 |

**SIM (`tests/test_sim_gateway.py`, 가짜 A 게이트웨이)**

| 테스트 | 검증 내용 |
|---|---|
| `test_sim_config_offers_airport_pickups_and_gates` | SIM 설정: 수거 S1~S4, 전달 G1~G8, 공항 좌표, 시작 지점·비용표는 A가 정함 |
| `test_sim_rejects_gate_as_pickup_before_calling_a` | 탑승구를 수거로 고르면 E가 422 (A 호출 없음) |
| `test_one_order_s4_to_g8_load_unload_and_home` | S4→G8 주문 → 실행 → 적재 → 하역 → HOME 복귀(`step_id` null) → `completed`, 인계 수락 2건, 요청 본문 필드 일치 |
| `test_handoff_before_arrival_is_rejected_by_a` | 도착 전 인계는 A가 `rejected` |
| `test_lost_handoff_response_is_resent_with_same_ids` | 인계 응답 유실 → 같은 mission_id·step_id·event_id 재전송 → A 수락 1건 |
| `test_lost_job_response_is_resent_with_same_mission_and_job` | 주문 응답 유실 → 같은 본문으로 재전송 → `ACCEPTED` |
| `test_resend_uses_stored_mission_id_not_a_new_one` | 재전송은 저장한 mission_id 사용 (A가 바뀌면 409 → `CONFLICT`, E가 추측하지 않음) |
| `test_503_unconfirmed_is_not_failure` | 503 unconfirmed → `UNCONFIRMED`, 재전송 후 수락 |
| `test_recovery_pending_then_resend_after_recovery` | 409 recovery_pending → `RECOVERY_PENDING`, 복구 후 같은 ID 수락 |
| `test_run_during_recovery_is_503_to_browser` | 복구 중 실행 요청은 브라우저에 503 |
| `test_two_orders_and_reuse_of_a_job_id` | 주행 중 새 주문 수락, 기존 주문 ID에 다른 지점을 지정하면 충돌 |
| `test_stale_mission_id_on_run_is_409` | 다른 mission_id 실행 요청 → 409 |
| `test_duplicate_wording_is_not_treated_as_accepted` | 재전송에서 'duplicate' 응답이 와도 SIM에서는 `ACCEPTED`로 해석하지 않음 |
| `test_state_unreachable_keeps_request_open` | A 연결 실패 시 mission_id를 못 읽으면 보내지 않고 `UNCONFIRMED` |
| `test_job_not_sent_while_a_down_is_sent_when_a_answers` | 그렇게 남은 주문은 A가 다시 응답하면 자동 동기화로 1번 보내져 `ACCEPTED` |
| `test_sim_auto_sync_resends_unconfirmed_handoff_a_never_processed` | A가 처리 못 한(503) 인계도 자동 동기화로 같은 event_id 재전송 → 수락 1건, 맞춘 뒤 재전송 없음 |
| `test_sim_auto_sync_waits_while_a_recovers` | A 복구 중에는 자동 재전송 안 함, 복구 후 1번 |
| `test_after_completion_run_is_rejected_and_same_order_replays` | 완료 후 실행 요청 거부, 최종 결과가 있는 주문은 다시 보내지 않음 |
| `test_sim_serves_airport_map_for_background` / `test_mock_has_no_map` | SIM은 공항 지도 원본(PGM)과 해상도·원점을 화면에 제공, MOCK은 지도 없음 |

## PC 관제 화면 (적재함 2칸)

개발 요청서([E_TWO_SLOT_UI.md](../docs/TEAM_GUIDES/E_TWO_SLOT_UI.md), PR #32) 1절 기준으로 `/` 화면을 개편했다. 기존 주문 등록·여러 주문·인계·재전송 기능은 그대로다.

- 상단: 환경(MOCK / 공항 SIM), A 연결, 웹 연결을 따로 표시. 복구 중·칸 불일치·결과 미확인 요청은 주황 표시로 우선
- 카메라 영역을 없애고 지도를 넓힘. 실제 위치가 없는 SIM은 현재 목표와 A가 승인한 방문 순서만 표시
- 진행 중인 주문: 구간, 상태, 인계 버튼(칸 번호 포함), 적재함 1·2번(센서 감지 + 확정 주문), 운행 승인
- 주문 표에 배정 칸, 최근 인계·오류·재전송 목록. 미션 UUID·비용표·전체 발신 기록은 **상세 기록**에
- 인계 버튼 판정은 `static/common.js`의 `judgeHandoff()` — 현장 인계 화면(`/handoff`)과 같이 쓴다
  - A `bag_slots.handoff_ready`가 참이고 칸 불일치·미확인·복구·연결 끊김·결과 미확인 요청이 없을 때만 켜짐
  - `bag_slots`가 없으면(센서 미사용) 기존 수동 인계
  - 누르면 바로 잠그고, 응답 뒤 `/api/state`로 다시 조회한 다음 풀림
- 주문 등록은 PR #34 규칙 그대로: 누를 때 `intent_id`를 만들어 탭에 보관, 응답을 못 받으면 **같은 요청 확인**, 접수 뒤 **새 주문 작성**. 웹 연결이 끊기면 마지막 상태를 흐리게 보이고 실행 요청·주문 등록을 잠근다
- 정지 배너는 종류별로 안내: 가방 이탈(재출발은 현장 화면), 칸 경보로 정지, **칸은 원래대로인데 정지가 남음**(현재 A에 푸는 절차 없음 → 관제 확인), **HOME 복귀 중 정지**, 그 밖 복구(10초 넘으면 '복구 지연')
- **운행 기록**: E가 A 상태 변화(정지·해제, 칸 경보·해제, 센서 신호 없음·다시 받음, A 응답 없음·다시 받음, 도착, 완료, 계획 거부·시간 초과)를 SQLite `state_events`에 남겨 최근 기록에 같이 보여 준다. **기록 내려받기 (CSV)** = 상태·주문·인계를 시간순 한 표(엑셀용 BOM). E가 상태를 확정하지 않고 A 값의 변화만 적는다
- 연결 감지: 서버는 바뀐 것이 없어도 2초마다 상태를 다시 보낸다(`KEEPALIVE_SEC`). PC·휴대폰은 6초 동안 받지 못하면 연결 끊김으로 보고 잠근 뒤 다시 연결한다(와이파이가 조용히 끊기는 경우)

MOCK 가상 적재함(`MOCK_BAG_SLOTS`, 기본 켬)은 A PR #32 `node.slot_status`·`handoff`·`claim_next_goal` 규칙을 따른다: 센서 조건이 맞지 않은 인계는 `rejected`, 칸이 배정과 다르면 출발·실행 요청 거부. 두 칸 시연이 되도록 MOCK 계획은 "칸이 남으면 수거 먼저" 단순 규칙을 쓴다(C 최적화 아님).

## 현장 인계 화면 `/handoff` (갤럭시 S24 가로)

로봇에 가로로 붙인 휴대폰에서 현장 직원이 적재·하역을 확인하고, 대기 중에는 짐 운반 주문을 등록하는 화면이다. PC 관제와 **같은 서버·같은 API**를 쓰고, 버튼 판정도 같은 `common.js judgeHandoff()`를 쓴다(센서 필수).

- 주소: `http://<E 서버 IP>:8000/handoff` (휴대폰과 E 서버가 같은 와이파이)
- 한 화면에 현재 지점, 주문 번호(주문 ID 뒤 4자리, 예 `#B36D`)·구간, 대상 칸, 안내 문구, 큰 버튼 하나(높이 84px)
- 이동·HOME 복귀 중에는 버튼 없이 안내만. 도착하면 대상 칸 센서 조건이 맞을 때만 "n번 칸 적재/하역 확인"이 켜진다
- 누르면 바로 "확인 중"으로 잠기고, 응답 뒤 `/api/state`와 기록을 대조한 다음 풀린다. 결과를 모르면 "같은 요청 다시 보내기" 버튼 하나만(같은 event_id)
- 연결 끊김, A 응답 없음, A 복구 중, 센서 미확인, 잘못된 칸 변경, 센서 미연동은 원인을 표시하고 잠근다. 웹이 직접 주행을 재개하지 않는다
- 가방 이탈 후 재출발 (PR #33, 공항 SIM 전용): A가 `bag_resume`을 줄 때만 "N번 칸 가방이 빠졌습니다"를 표시하고, `bag_resume.ready`일 때만 **재적재 확인 및 출발** 버튼 하나를 켠다. 누른 순간의 `mission_id`·`attempt_id`로 `POST /api/mission/resume`을 한 번만 보낸다(자동 재전송·자동 호출 없음). 409는 상태를 다시 읽고, 504·응답 유실은 "결과 확인 중"으로 잠근 뒤 상태를 읽는다. PC 관제에는 표시만 하고 버튼은 두지 않는다
- 오른쪽 위 `!`: 이 미션의 최근 기록(읽기 전용, 알림 표시 없음). 인계·주문 기록 + 운행 기록 + 이 단말의 연결 기록
- **짐 운반 주문:** 대기 중·출발 대기에만 보인다. 현재 위치와 **짐 운반 주문 ›** 버튼이 있고, 누르면 수거·전달 지점을 골라 등록한다. 등록만 하고 **실행(출발)은 PC 관제**가 요청한다. PC와 같은 `intent_id` 규칙이라 응답을 못 받으면 **같은 요청 확인**으로 같은 주문만 확인한다
- 위치는 A의 `robot.at`만 쓴다. 위치가 없으면 "로봇 위치 미확인"으로 표시하고 HOME으로 가정하지 않는다. 연결이 끊기거나 A가 복구 중이라 주문을 확인할 수 없으면 머리줄에 "주문 상태 미확인"으로 표시한다
- 인계 결과가 10초 넘게 오지 않으면 "서버 확인이 필요합니다"로 바뀐다. 버튼은 계속 잠겨 있고 결과가 오면 원래 안내로 돌아간다
- 정지 안내: 칸 경보로 정지(되돌릴 칸 표시), 칸은 원래대로인데 정지가 남음·HOME 복귀 중 정지·10초 넘는 복구 → "관제 담당자에게 알려 주세요"
- 확인한 화면 크기: 800×360, 780×300(주소창 보임), 780×360, 915×412, 740×340 — 넘침 없음. 실제 S24에서는 아직 확인하지 않았다

## API (브라우저 → E)

`GET /api/state` 응답과 `/ws` 메시지의 최상위 필드 `read_id`는 E가 A 상태 조회를 시작한 순서대로 매기는 화면용 번호다. PC와 휴대폰은 같은 웹소켓 연결에서만 이 번호를 비교해 늦게 도착한 이전 상태를 걸러낸다. 미션 진행과 인계 완료는 `a_state`로 확인한다.

E를 재시작하면 조회 번호는 1부터 다시 시작한다. 재접속한 화면은 이전 연결의 번호와 비교하지 않는다. E 프로세스마다 번호를 따로 매기므로 HTTP와 웹소켓을 서로 다른 프로세스가 처리하면 두 응답의 순서를 보장할 수 없다.

| 메서드 | 경로 | 설명 |
|---|---|---|
| GET | `/api/config` | 실행 모드, 지점, 수거·전달 후보(`pickups`, `dropoffs`), 지점 출처, 시작 지점·비용표(SIM은 null = A가 정함), 배경 지도(`map`) |
| GET | `/api/map/image` | 배경 지도 원본 PGM (지도가 없으면 404) |
| GET | `/handoff` | 현장 인계 화면 (휴대폰 가로) |
| GET | `/api/state` | A 상태(`a_state`: A 상태 값 그대로) + E 발신 기록 |
| GET | `/api/events?limit=` | 운행 기록 (최근 것부터, 기본 200) |
| GET | `/api/events.csv` | 운행 기록 + 주문 + 인계 기록 내려받기 (CSV) |
| WS | `/ws` | 위 상태를 변경 시 전송 + 바뀐 것이 없어도 2초마다 재전송 |
| POST | `/api/job-requests` `{pickup, dropoff}` | Job 요청. 선택 필드 `intent_id`는 소문자 16진수 32자리 |
| POST | `/api/job-requests/{request_id}/retry` | 같은 ID 재전송 |
| POST | `/api/mission/hold` `{mission_id}` | 현재 미션 정지 요청, 결과는 `a_state.control_hold`로 확인 |
| POST | `/api/mission/release` `{mission_id, hold_id}` | 현장 확인 후 해당 정지만 해제. 응답 유실 시 상태부터 조회 |
| POST | `/api/mission/run` `{mission_id}` | 미션 실행 요청 (INTERFACES §11.1). A가 허용 여부 결정 (SIM: A `POST /v1/run`) |
| POST | `/api/handoffs` `{mission_id, step_id}` | 인계 요청 (새 event_id). 같은 단계에 결과 미확인·수락 기록이 있으면 409 |
| POST | `/api/handoffs/{event_id}/retry` | 같은 event_id 재전송 (최종 결과가 있으면 재전송하지 않음) |
| GET | `/api/recovery` | 시작 시 실제 재전송을 시도한 주문·인계 건수 (보류 건 제외) |
| POST | `/api/mock/faults` | MOCK 전용 결함 주입 (`drop_next_ack`, `timeout_next`, `not_ready`) |
| POST | `/api/mock/sensors` `{slot, value}` / `{auto}` / `{enabled}` | MOCK 전용 가상 적재함 센서. `value` true 감지 / false 비어 있음 / null 미확인. `auto`: 도착 1.5초 뒤 대상 칸 자동 변경. `enabled:false`: 센서 미연동(`bag_slots` 없음) |

## 구조

```
web_control/
├── app/
│   ├── main.py             # FastAPI, create_app() 팩토리 (테스트에서 임시 DB·대역 주입)
│   ├── db.py               # SQLite: job_requests, handoff_events
│   ├── timeline.py         # 운행 기록 (A 상태 변화 → state_events)
│   ├── requests_service.py # 기록 → 전송 → 결과 / 재전송 / 재시작 복구
│   ├── mission_client.py   # E→A 계약 (A register_jobs·handoff 모양의 Protocol)
│   ├── http_mission.py     # SIM: A HTTP/JSON 게이트웨이 어댑터 (WEB_SIM.md)
│   └── mock_mission.py     # A 테스트 대역 (MOCK 전용)
├── static/                 # 관제 화면
├── config/waypoints.json   # MOCK: D 공용 지점 사본 (tb3_sandbox, 화면 표시용, P-014)
└── tests/
```

## 미구현·미검증

- **REAL 미구현.**
- MOCK의 Job 재전송: 같은 주문 재전송 시 MOCK 대역의 `duplicate job or step` 거절을 "이미 등록됨"으로 해석한다(재전송일 때만, MOCK 한정).
  SIM에서는 이 해석을 쓰지 않는다 (WEB_SIM.md).
- A·E 재시작 후 DB·미션 상태 대조는 SIM(VM)에서 했다(A 같은 DB 재시작, E 재시작 복구, 같은 ID 재전송 1회 반영). 가이드의 반복 대조 자동화는 하지 않았다.
- 카메라·로봇 실시간 위치 표시는 토픽(P-005) 결정 후. A 게이트웨이 상태에는 로봇 위치가 없어 SIM 화면은 지점·현재 목표·남은 계획만 표시한다.
- **두 칸 화면의 실제 A 연결:** VM(2코어, 12/08~10)에서 확인함 — slot_lab(실제 A + 가짜 주행): A `verify_browser.py` PASS, 1~11단계·경보 유지·시나리오 97개 중 96개(실패 1건은 시험 스크립트 옛 문구), 공항 SIM(Gazebo·Nav2, `--sim-bag-stop`): 재출발 승인 화면·이동 중 주문 추가 통과. 남은 것: 적재 전 빈 칸 감지로 정지하면 꺼내도 A가 정지를 풀지 않고 `bag_resume`도 주지 않아 현장에서 풀 방법이 없음(A 확인 필요, 화면은 '관제 담당자에게' 안내), 재출발 `ready`가 1~3초마다 잠깐 거짓(고부하 VM 측정), 인계 거부 응답에 사유 없음
- **센서 한계:** 적외선은 칸이 가려졌는지만 안다. 무엇이 들어 있는지·맞는 가방인지는 모른다 (화면 문구도 '감지됨'으로 표현)
- **현장 인계 화면 실기기:** 갤럭시 S24 실제 화면·터치는 아직 확인하지 않았다 (브라우저 크기 맞춤 시험만)
- 가이드 3번 중 **B·C·D 실험 레코드의 환경·설정 버전별 저장·조회**는 다음 PR. (인계 대기/이동 중 구분 표시는 있음)
- 다음 PR 후보(VM에서 시험한 기능): 미션 기록 패널, A 거부 사유를 쉬운 말로 표시, 비용표 기반 계획·빈 차 거리 표시

## 강의실 무적재 이동 (`/navigate`, 로컬 MOCK)

현재 위치 → S1 이동·HOME 별도 요청·상태 확인·취소 화면. `docs/REAL_NAVIGATION_API.md` v1 기준, A의 로컬 MOCK만 연결한다. 실행·규칙·시험 결과·A 확인 사항은 [NAVIGATE.md](NAVIGATE.md).

## 미하역 알림과 현장 연동

PC와 직원 화면은 현재 하역 단계의 `a_state.unloading_alert`를 표시한다. SIM에서는 A가 단계를 결정한다. MOCK에서는 두 칸 센서를 켜고 자동 변경을 끈 뒤 하역할 칸을 점유한 채 기다린다. 30초에 직원에게 다시 안내하고 60초에 관제 지원을 요청한다. 센서 단절이나 잘못된 칸 변경이 있으면 연속 대기를 다시 측정한다. 짐을 꺼낸 뒤에도 직원 확인이 필요하다.

REAL 형식의 무적재 요청은 [별도 로컬 관제 세션](../experiments/classroom_prep/real_field/E_CONSOLE.md)에서 시험한다. 기존 웹 앱의 MOCK·SIM 모드 및 물류 실행 범위는 그대로다.

PC와 직원 화면의 상단 스피커 버튼이나 팝업의 **알림음 켜기**를 누르면 현재 탭에서 미리 듣기가 재생된다. 브라우저를 새로 열거나 새로고침하면 다시 켜야 한다. 직원 안내는 주황색 팝업과 2회 신호, 관제 지원은 빨간색 팝업과 3회 신호로 표시한다. **알림 닫기**는 화면의 팝업만 닫는다. 배너와 인계 확인 조건은 그대로 유지된다.
