# MOVEIT · 관제 화면 개편 및 갤럭시 S24 인계 화면 제작 요청

**대상** 강연주(E) · **상태** A↔E 검토용 초안

기존 FastAPI 서버와 인계 기록을 그대로 사용합니다. PC에서는 여러 주문의 진행과 예외를 보고, 로봇 옆 직원은 지금 어느 칸에서 무엇을 해야 하는지 확인합니다. 아래는 같은 시점의 두 화면 예시입니다.

먼저 [두 칸 테스트 화면 실행 방법](../../experiments/slot_lab/README.md)을 따라 가상 적재와 하역을 확인할 수 있습니다. `/lab/`은 개발용 조작 화면이며 새로 만들 현장 단말 경로는 `/handoff`를 제안합니다.

## 1. PC 관제 화면 수정 · 기존 경로 /

```text
MOVEIT   공항 수하물 운반          SIM  ·  A 연결  ·  웹 연결
┌─────────────────────────────┬───────────────────────────┐
│ 공항 지도                    │ G8 도착 · 하역 확인 대기    │
│ HOME / S1~S4 / G1~G8         │ 주문 A  S4 → G8           │
│ 현재 목표 G8 강조            │ 1번  B · 감지됨            │
│ 승인된 방문 순서 표시         │ 2번  A · 비어 있음 / 확인 전 │
│                             │ 다음 G7 · 계획 v2          │
├─────────────────────────────┴───────────────────────────┤
│ 수거 [S4]  전달 [G8]  [주문 등록]   [미션 실행 요청]        │
│ 주문별 구간 · 배정 칸 · 수거 · 전달 · 처리 상태              │
│ 최근 인계 / 오류 / 재전송 내역               [상세 기록]    │
└─────────────────────────────────────────────────────────┘
```

- 상단에 환경과 연결 상태를 각각 표시합니다. 복구·미확인·칸 불일치는 일반 진행 문구보다 우선합니다.
- 미연동 카메라의 검은 영역은 접고 지도를 넓힙니다. 공항 지도와 좌표는 설정에서 읽습니다. 실제 위치가 없으면 목표만 표시합니다. 지점 연결선에는 ‘방문 순서’라고 표시합니다.
- 1·2번 칸은 각각 센서 감지와 확정 주문을 함께 보여줍니다. 예시의 2번 칸은 가방을 내렸지만 아직 인계가 확정되지 않았습니다. 두 센서가 모두 알려진 경우에만 ‘감지 1/2’처럼 합산합니다.
- 이동 중 추가 주문을 허용합니다. 현재 목표와 승인된 순서를 유지하고 A의 계획 버전이 바뀐 뒤 갱신합니다. 주문 접수, 미션 실행, 인계는 서로 다른 조작입니다.
- 긴 UUID, 비용표 버전, 개발용 로그는 상세 보기로 옮깁니다. MOCK 결함 주입은 테스트 모드에만 둡니다. 기존 인계와 재전송 기능을 유지합니다.

## 2. 갤럭시 S24 가로 화면 신규 제작 · 제안 경로 /handoff

```text
MOVEIT   G8 도착                         ● 연결됨
┌───────────────────────┬────────────────────────┐
│ 1번 칸   B · 감지됨     │ 주문 A  S4 → G8          │
│ ▶ 2번 칸 A · 비어 있음  │ 2번 칸에서 내렸나요?     │
│                       │ [  2번 칸 하역 확인  ]   │
└───────────────────────┴────────────────────────┘
```

로봇에 가로로 고정한 휴대폰에서 직원이 사용합니다. 1번과 2번은 실제 부착한 번호표와 맞춥니다. 지도, 주문 등록, 일반 실행·복구 조작, 원시 로그는 제외합니다. 가방 이탈에 한해 §5의 승인 버튼을 제공합니다. PC와 같은 웹 서버에서 별도 주소로 엽니다.

- 가로 화면 한 장에 현재 지점, 주문 구간, 대상 칸, 행동 안내, 큰 버튼 하나를 배치합니다. 브라우저 주소창이 보이는 상태도 확인합니다. 800×360 CSS 픽셀을 작은 화면 점검 예로 삼고 실제 기기에서 다시 확인합니다. 기기 해상도를 고정하지 않습니다.
- 버튼은 높이 64 CSS 픽셀 이상을 권장합니다. 칸 번호와 동작은 큰 글씨로 쓰고 색상 외에도 테두리·아이콘·문구로 구분합니다.
- 이동 중에는 ‘G8으로 이동 중’, 복귀 중에는 ‘HOME 복귀 중’만 안내합니다. 도착 후에는 ‘2번 칸에 가방을 넣어 주세요’ 또는 ‘2번 칸에서 가방을 꺼내 주세요’로 바꿉니다. 신호가 맞을 때만 ‘2번 칸 적재 확인’ 또는 ‘2번 칸 하역 확인’을 활성화합니다.
- 누른 즉시 잠그고 ‘확인 중’을 표시합니다. 수락 후에는 A의 다음 상태를 기다립니다. 응답이 없으면 기록부터 조회하고 기존 요청만 재전송합니다. 새 인계 버튼과 재전송 버튼을 동시에 두지 않습니다.
- 연결 끊김, 복구 중, 센서 미확인, 잘못된 칸 변경은 각각 원인을 표시하고 새 인계를 막습니다. ‘복구 확인 중’에 주행 문구를 겹쳐 표시하지 않습니다. 웹이 직접 주행을 재개하지 않습니다.

## 3. 기존 통신 경로와 수정할 코드

브라우저는 E 서버에만 연결합니다. [app.js](../../web_control/static/app.js)의 api(), connect(), renderMission(), retryHandoff(), draw()를 참고하고 두 화면의 연결·버튼 판정은 공통으로 사용합니다. [main.py](../../web_control/app/main.py)의 snapshot()이 [http_mission.py](../../web_control/app/http_mission.py)에서 읽은 A 상태를 a_state에 넣습니다. [requests_service.py](../../web_control/app/requests_service.py)가 요청 ID와 재시도 기록을 관리합니다.

| 목적 | 브라우저 → E | E → A 또는 데이터 |
|---|---|---|
| 지도·지점 | GET /api/config, GET /api/map/image | map, waypoints, pickups, dropoffs |
| 최초 조회·재접속 | GET /api/state | GET /v1/state → a_state |
| 변경 수신 | WebSocket /ws | 같은 스냅샷을 변경 시 수신. 접속 직후에도 1회 수신 |
| 주문 등록 | POST /api/job-requests · pickup, dropoff | POST /v1/jobs |
| 미션 실행 | POST /api/mission/run · mission_id | POST /v1/run |
| 재적재 후 출발 승인 (§5) | POST /api/mission/resume · mission_id, attempt_id | POST /v1/resume · 자동 재전송 금지 |
| 신규 인계 | POST /api/handoffs · mission_id, step_id | E가 event_id를 발급해 POST /v1/handoffs |
| 결과 미확인 | GET /api/handoffs, POST /api/handoffs/{event_id}/retry | 기존 mission_id, step_id, event_id 그대로 재전송 |

A 게이트웨이의 [WebMission.snapshot()](../../ros2_ws/src/mission_manager/mission_manager/web_gateway.py)이 2칸 모드에서 제공하는 선택 필드 예시입니다. 아래는 일부 필드만 발췌한 예입니다. 센서 값은 아직 시험용 입력입니다.

```json
{
  "a_connected": true,
  "a_state": {
    "mission_id": "M1",
    "current_goal": {"waypoint_id": "G8", "step_id": "A-DROPOFF"},
    "waiting_confirmation": true,
    "handoff_requires_run": false,
    "recovery_required": false,
    "bag_slots": {
      "jobs": ["B", "A"],
      "occupied": [true, false],
      "target_slot": 2,
      "alarm": false,
      "handoff_ready": true,
      "dispatch_ready": false
    }
  }
}
```

- 배열의 첫 값이 1번 칸입니다. jobs는 인계가 확정된 주문 ID이며 null이면 미배정입니다. occupied는 true 감지, false 비어 있음, null 미확인입니다. 센서는 물품의 신원을 식별하지 않습니다.
- target_slot은 1, 2 또는 null입니다. 현재 주문은 current_goal.step_id로 steps를 찾아 job_id와 kind를 읽습니다. 적재 직전에는 해당 칸의 jobs 값이 아직 null일 수 있습니다.
- A 재시작 후 도착이 확인되면 waiting_confirmation과 handoff_requires_run이 함께 true가 될 수 있습니다. 이때 도착 안내는 표시하고 새 인계 버튼에 “관제에서 미션을 다시 승인해 주세요”를 표시합니다. 재승인 후 handoff_requires_run이 false가 되면 센서 조건을 다시 확인합니다. 이미 접수한 이벤트의 결과는 같은 ID로 조회할 수 있습니다.
- handoff_ready는 센서 조건입니다. dispatch_ready는 출발 전 적재 대조 결과이며 주행 승인과 별개입니다. 하역 직후에는 위 예시처럼 두 값이 다를 수 있습니다. alarm은 예상 밖의 변경을 뜻합니다.
- bag_slots 자체가 없으면 기존 PC의 수동 인계 흐름을 유지하고 ‘센서 미사용’을 표시합니다. 2칸 전용 단말은 ‘센서 미연동’으로 잠급니다. 시연용 가상 값은 MOCK에서만 주입합니다.

기존 WebSocket 수신부에서 다음처럼 읽습니다. wsConnected는 연결 종료 즉시 false로 바꾸고 재접속 후 새 상태를 받은 뒤에만 복구합니다.

```js
const a = snap.a_state ?? {};
const slots = a.bag_slots;
const step = a.steps?.find(s => s.step_id === a.current_goal?.step_id);
const canConfirm = wsConnected && snap.a_connected && !a.recovery_required
  && a.waiting_confirmation && a.handoff_requires_run !== true
  && step?.status === 'waiting_confirmation'
  && slots?.handoff_ready === true && !slots.alarm
  && !submitting && !hasOpenEvent;
button.disabled = !canConfirm;
button.onclick = canConfirm ? async () => {
  if (submitting) return;
  submitting = true;
  button.disabled = true;
  try {
    const result = await api('/api/handoffs', {
      method: 'POST',
      body: JSON.stringify({mission_id: a.mission_id, step_id: step.step_id})
    });
    // result.status를 표시하고 최신 상태를 다시 조회한다.
  } finally {
    // 오류가 나도 버튼을 즉시 다시 열지 않는다.
    // 화면에서 /api/state와 기존 요청 기록을 대조한 뒤 잠금을 해제한다.
    await refreshAndReconcile();
  }
} : null;
```

위 코드는 표시 조건을 설명하는 예시입니다. api()는 기존 함수를 사용하고 refreshAndReconcile()은 재조회와 잠금 해제를 위해 화면에서 구현합니다. 응답을 못 받아도 같은 요청의 결과가 확인될 때까지 새 요청을 만들지 않습니다. 새 상태를 그릴 때 이전 버튼 핸들러를 제거하고 비활성 여부도 갱신합니다. hasOpenEvent는 해당 미션·단계에 PENDING_SEND, UNCONFIRMED, RECOVERY_PENDING 기록이 있는지 확인합니다. HTTP 201은 요청 등록을 의미하므로 실제 결과는 status와 새 A 상태로 확인합니다.

## 4. 완료 확인

1. PC에서 S4 → G8을 접수하고 단말에서 지정 칸 적재·하역을 확인합니다. 버튼을 연속으로 눌러도 완료는 한 번이고 HOME 복귀에는 인계 버튼이 없습니다.
2. 두 칸을 채운 뒤 한 칸만 비우면 해당 칸만 바뀝니다. 다른 칸의 주문은 유지되며 잘못된 칸을 비우면 완료할 수 없습니다.
3. 센서 미확인, 연결 종료, A 재시작, ACK 유실 및 같은 이벤트 재전송을 재현합니다. 두 화면이 동일한 주문과 단계를 표시해야 합니다.
4. PC와 S24 가로 화면 캡처, MOCK 확인 결과, 실제 A 연결 여부를 구분해 Draft PR에 남겨 주세요. 실물 센서·실차 검증은 장착 후 별도로 진행합니다.

## 5. S24 재적재 확인 및 출발 공항 SIM

**E가 구현할 부분은 현장 화면의 버튼과 상태 표시다.** [E 서버](../../web_control/app/main.py)와 [A 게이트웨이](../../ros2_ws/src/mission_manager/mission_manager/web_gateway.py)에 재출발 API가 있다. AI 작업 시 이 절과 [SIM 실행 계약](../../ros2_ws/src/mission_manager/WEB_SIM.md)을 함께 읽는다. 기존 주문·인계·실행 API를 재출발에 사용하지 않는다.

1. `/ws` 또는 `GET /api/state`의 최신 `a_state`를 읽는다. `bag_resume`이 없거나 null이면 재출발 버튼을 숨긴다. 일반 복구는 기존 안내만 유지한다.
2. `bag_resume: {"slots":[1],"ready":false}`면 **1번 칸 가방 이탈 감지**를 표시한다. slots는 1부터 시작하며 여러 칸일 수 있다. 정지 요청만으로 정지 완료를 표시하지 않는다. “로봇이 완전히 멈춘 것을 확인한 뒤 원래 칸에 가방을 다시 넣어 주세요.”라고 안내한다. 두 칸이 복원돼도 ready가 false면 “재출발 조건 확인 중”으로 잠근다.
3. 아래 조건을 모두 만족하면 큰 **재적재 확인 및 출발** 버튼 하나만 켠다. 실제 가방과 주문표, 주변 안전을 직원이 확인한 뒤 누른다. 센서 복구, 재접속, 새로고침으로 자동 호출하지 않는다.

```js
const a = snap.a_state;
const canResume = wsConnected && snap.a_connected && a?.source === 'SIM'
  && a.recovery_required === true && a.bag_resume?.ready === true
  && !!a.mission_id && !!a.current_goal?.attempt_id && !submitting && !hasOpenEvent;
```

4. 클릭 순간 화면에 표시된 두 ID를 고정하고 중복 터치를 즉시 잠근다. E에 아래 요청을 한 번만 보낸다. 예시 값은 실제 상태값으로 바꾼다. `attempt_id`는 멈춘 시도의 `current_goal.attempt_id`다. 새 ID를 만들거나 최신 시도의 ID로 바꿔 재전송하지 않는다.

```http
POST /api/mission/resume
Content-Type: application/json

{"mission_id":"현재 미션 ID","attempt_id":"멈춘 주행의 시도 ID"}
```

| E 응답 | 화면 처리 |
|---|---|
| 200, outcome=accepted, attempt_id=새 시도 ID | “재출발 승인됨” 표시 후 최신 상태를 읽는다. 실제 이동·도착은 A 상태로만 표시한다. |
| 409 | 조건 미충족 또는 이미 변경된 시도다. 상태를 다시 조회한다. 이전 버튼은 폐기한다. |
| 422 | 필드와 ID를 점검한다. |
| 504, 5xx, 응답 유실, 연결 끊김 | “결과 확인 중”으로 잠근다. 재연결 후 상태를 읽는다. 자동 재시도하지 않는다. |

새 상태에서 기존 시도가 바뀌면 과거 요청을 종료한다. 같은 시도가 여전히 승인 가능할 때만 직원이 다시 확인할 수 있다. 일반 인계 버튼과 재출발 버튼은 동시에 켜지 않는다. 재출발은 인계가 아니므로 인계 원장과 자동 재전송 큐에 넣지 않는다.

**화면 검수** — S4 적재 후 G8 이동 중 1번 칸 이탈 → 빈 칸·다른 칸·신호 미확인에서 잠금 → 원래 칸 복원만으로 출발하지 않음 → 승인 1회 → G8 하역 → HOME. 중복 클릭과 응답 유실도 확인한다. 이 기능으로 실차 비상 정지를 해제할 수 없다.
