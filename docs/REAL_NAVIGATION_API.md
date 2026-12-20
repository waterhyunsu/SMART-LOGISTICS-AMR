# MOVEIT · 강의실 무적재 이동 API v1

> [A-1 통합 MOCK 실행과 재현](../experiments/classroom_prep/operator/A1_MOCK.md) · 무적재 점유 중 물류 `POST /v1/run`은 HTTP 200과 `outcome=rejected`, `reason=owner_busy`를 반환한다. 물류 점유 중 유효한 새 무적재 요청은 HTTP 409와 `reason=owner_busy`로 거절한다. 주문 등록만으로는 점유하지 않는다.

**A 윤현수 → E 강연주 구현 기준 · 2026-12-17 · [초안-팀합의필요]**

[OpenAPI 3.1 파일](real_navigation.openapi.yaml) · [기존 요청 예제 13건](../experiments/classroom_prep/operator/examples.json) · [실차 검증 순서](SIM_TO_REAL.md)

첫 목표는 순정 Waffle Pi가 **현재 위치에서 S1으로 이동하고 도착 결과를 관제에 표시**하는 것이다. HOME 복귀는 사용자가 따로 요청한다. 상판, 물품 인계, 적외선 센서, 다중 주문은 이 흐름에서 제외한다.

> A의 [로컬 MOCK 실행 방법](../ros2_ws/src/mission_manager/NAVIGATION_MOCK.md)에 따라 네 경로를 시험할 수 있다. 현재는 **MOCK만** 연결한다. 기존 [SIM 게이트웨이](../ros2_ws/src/mission_manager/WEB_SIM.md)의 도메인·시뮬레이션 시간 제한과 E의 REAL 차단을 유지한다.

[D 연동 통합 MOCK](../experiments/classroom_prep/dispatch/UNIFIED_MOCK.md)은 E 물류와 무적재 이동에 같은 A 장부를 사용한다. 주행 수락 뒤 최종 결과를 받지 못하면 기본 30초 후 `REVIEW`로 전환한다. 이 시간은 격리 시험용이다. E는 자체 타이머로 도착·실패·정지를 확정하지 않고 기존 명령을 조회한다.

## 1. 누가 무엇을 결정하나

브라우저 → **E FastAPI** → **A Mission Manager** → **D Nav2** 순으로 요청한다. 브라우저는 E에만 연결한다. 아래 경로는 E 서버가 A에 호출할 HTTP/JSON 계약이다. E의 브라우저용 경로는 E가 관리한다.

- **A**가 지도 버전, 지점 목록, 현재 위치, 진행 가능 여부, 명령 장부와 최종 판정을 관리한다. C·D의 준비 상태와 현장 승인을 확인하고 D에 한 번만 목표를 보낸다.
- **E**는 사용자 조작 하나에 ID 하나를 발급해 전송 전에 저장한다. 화면에는 A가 확인한 값만 표시한다. 위치, 승인, 속도, 목표 UUID, 도착 결과는 입력받지 않는다.
- **호환성** · 기존 `GET /v1/state`는 물류 상태 조회에 그대로 쓴다. 단독 이동을 물류의 `current_goal`, Job 또는 인계로 표현하지 않는다. 물류 미션과 단독 이동은 한 기체를 동시에 점유할 수 없다.

## 2. E가 호출할 네 가지 API

| 메서드와 경로 | 요청 | HTTP 200 응답 |
|---|---|---|
| `GET /v1/navigation/context` | 본문 없음 | 현재 위치, 지도, 선택 가능한 지점, 새 명령 접수 가능 여부, 활성 ID |
| `POST /v1/navigation/commands` | 아래 3개 필드만 | 새 명령 또는 같은 명령의 최신 영수증 |
| `GET /v1/navigation/commands/{command_id}` | 본문 없음 | 지정한 명령의 최신 영수증 |
| `POST /v1/navigation/commands/{command_id}/cancel` | 본문 없음 | 해당 명령의 취소 처리 상태 또는 이미 확정된 결과 |

HTTP 200은 요청 처리가 확인됐다는 뜻이다. 주행 진행과 도착은 반드시 영수증의 `state`로 판단한다. 본문은 UTF-8 JSON 객체다. 조회 응답은 캐시하지 않는다. 신규 경로가 없으면 무적재 화면만 잠그고 물류 API로 우회하지 않는다.

### ① 화면 진입 및 재연결

`GET /v1/navigation/context`의 예시다. 아래 지도와 위치는 화면 개발용 합성값이다.

```json
{
  "mode": "MOCK",
  "map_revision": "classroom-example-01",
  "waypoints": ["S1", "HOME"],
  "current_pose": {"frame_id": "map", "x_m": 2.2, "y_m": 2.35, "yaw_rad": 0.0},
  "ready": true,
  "blocked_reason": null,
  "active_command_id": null,
  "can_cancel": false
}
```

- 출발지는 현재 추정 위치다. 사용자가 좌표를 입력하지 않는다. A는 오래되거나 신뢰할 수 없는 위치를 `null`로 보내고 E는 ‘위치 미확인’을 표시한다. 지도 또는 위치를 모르면 `ready=false`다.
- `map_revision`은 지도와 지점 좌표를 함께 식별한다. 둘 중 하나라도 바뀌면 버전을 바꾸고 기존 선택을 지운다. 지점은 응답의 `waypoints`만 사용한다.
- `blocked_reason`은 접수 가능할 때 `null`, 준비 불충족 시 `not_ready`, 복구 확인 중 `review`, 다른 작업이나 진행 중 명령이 점유하면 `owner_busy`다. 최신 context만 반영하고 뒤늦은 조회 응답은 버린다.
- `ready`는 **새 요청 접수 가능 여부**다. 활성 명령이 있으면 `ready=false`여도 기존 상태를 계속 조회한다. `can_cancel`은 그 활성 명령에만 적용한다. 연결이 끊기거나 응답 모드가 화면 모드와 다르면 조작을 잠근다.
- E는 복원한 미확인 ID와 A의 `active_command_id`를 각각 조회한다. 다른 ID의 응답을 현재 명령에 덮어쓰지 않는다. 새로고침 후 같은 ID의 결과를 복구하기 전까지 새 요청을 만들지 않는다.

### ② 사용자가 S1 선택 후 이동 요청

```json
{"command_id":"A03","waypoint_id":"S1","map_revision":"classroom-example-01"}
```

`command_id`는 1~64자의 영문·숫자·밑줄·하이픈만 허용한다. 실제 E 구현에서는 충돌을 피하도록 UUID를 권장한다. 예제의 짧은 ID는 시험 전용이다. 지점과 지도 버전은 대소문자까지 일치해야 한다.

### ③ 접수 및 상태 조회

```json
{
  "command_id": "A03",
  "waypoint_id": "S1",
  "map_revision": "classroom-example-01",
  "goal_uuid": "067c554fd6384688b62cafa184425cb2",
  "state": "ACCEPTED",
  "revision": 1
}
```

A가 예약한 목표 UUID는 32자리 소문자 16진수다. `revision`은 명령별로 1부터 시작하며 상태 변경 시 증가한다. 같은 상태를 재조회하면 유지한다. E는 같은 명령의 낮은 버전을 무시한다. 같은 버전에 내용이 다르거나 UUID가 바뀌면 결과 확인을 요청하고 조작을 잠근다. E의 화면 갱신 순번 `read_id`는 이 버전을 대체하지 않는다.

| A의 상태 | 화면과 후속 처리 |
|---|---|
| `ACCEPTED` | 접수 완료. D의 목표 수락 전에는 이동 중으로 표시하지 않는다. |
| `NAVIGATING` | D가 일치하는 목표의 주행을 보고했다. |
| `WAITING_OBSTACLE` | A가 장애물 대기를 확인했다. 동일 목표의 주행 재개는 A의 상태 갱신을 기다린다. |
| `CANCELING` | 취소 처리 중. 이동·취소 중복 입력을 잠그고 기존 ID를 조회한다. |
| `ARRIVED` | A가 해당 목표의 도착을 확정했다. HOME은 새 ID로 따로 요청한다. |
| `FAILED` / `CANCELED` | 실패 또는 취소 결과가 확정됐다. 다음 이동은 새 준비 확인과 승인이 필요하다. |
| `REVIEW` | 결과·정지·소유권 확인 필요. 새 목표를 막고 현장 확인을 기다린다. |
| `CLOSED_UNCONFIRMED` | 현장 확인 후 결과 미확인으로 종결했다. 도착·성공으로 집계하지 않는다. |

대기 화면은 활성 ID가 없고 준비가 끝난 경우에만 ‘이동 가능’으로 표시한다. `IDLE`은 화면 표시다. `UNCONFIRMED`도 E의 통신 상태이며 A의 마지막 주행 상태와 따로 표시한다.

### ④ 취소와 복구

[격리된 A·D 연동 검사](../experiments/classroom_prep/dispatch/README.md#단일-목표-취소와-정지-확인)에서 A는 D의 접수와 Nav2의 목표 수락을 모두 확인한 뒤 취소를 허용한다. 취소 수락 이후에도 최종 취소 결과, 지속적인 정지 관측, D의 하위 동작 종료와 대기 중인 송신 부재를 확인하는 동안 `CANCELING`을 유지한다. E는 최신 context의 `can_cancel`을 사용하고, 취소 버튼을 누른 시점에 완료를 표시하지 않는다.

- 취소는 선택한 ID의 목표 한 건에만 적용한다. 새 요청을 보낼 수 없는 주행 중에도 `can_cancel=true`이면 취소할 수 있다. 취소 경로가 검증되기 전에는 REAL에서 이 값이 항상 거짓이다. MOCK에서는 버튼을 시험할 수 있다. 화면에 ‘비상정지’로 표시하지 않는다.
- 최초 취소를 받으면 A는 같은 목표에 대한 취소 의도를 먼저 저장한다. 반복 요청은 현재 영수증을 돌려준다. 취소 중에는 `CANCELING`, 이미 끝났으면 기존 최종 결과를 그대로 반환한다. 아직 취소가 불가능한 활성 명령은 `409 cancel_unavailable`, 원래 접수 거절된 ID는 기존 거절로 응답한다. 새 명령을 취소하지 않는다.
- 취소 접수만으로 실제 정지나 `CANCELED`를 확정하지 않는다. 도착과 취소가 경합하면 같은 목표의 검증된 최종 결과로 판정하고, 결과가 모순되거나 불명확하면 `REVIEW`로 전환한다.
- `CANCELED` 또는 `FAILED`로 종결하려면 A가 일치하는 최종 취소·실패 결과와 더불어 D의 활성 목표 및 지연 송신 부재, 현장 정지 확인을 모두 확보해야 한다. 하나라도 불명확하면 `REVIEW`를 유지한다.
- A가 재시작하거나 기체의 준비·소유권을 확인할 수 없게 되면 미완료 명령을 `REVIEW`에 둔다. 늦은 도착 통지만으로 해제하지 않는다. 현장에서 실제 정지를 확인하고 D의 활성 목표와 지연 송신이 없음을 대조한 뒤 A가 승인해야 해제한다. 재개·재송신은 자동으로 하지 않는다.

## 3. 중복 및 오류 처리

```json
{"error":"conflict","reason":"unknown_stop_or_map"}
```

| HTTP | `error` | `reason` 예시와 E의 처리 |
|---|---|---|
| 409 | `conflict` | `unknown_stop_or_map` 지도 갱신 · `owner_busy` 다른 작업 확인 · `not_ready` 준비 확인 · `command_id_conflict` 기존 요청 대조 · `cancel_unavailable` 기존 상태 재조회 · `retired_command` 미접수 ID 사용 종료 |
| 422 | `invalid_input` | `invalid_id` 또는 `invalid_request`. 필드·형식을 수정한다. |
| 404 | `not_found` | `unknown_command`. 조회·취소 대상이 확인되지 않는다. 자동 재발급하지 않는다. |
| 503 | `unconfirmed` | `result_unknown`. 시간 초과·응답 유실·해석 불가와 같이 결과 미확인으로 표시하고 기존 ID를 조회한다. |

1. A는 형식 검증 후 저장된 ID를 먼저 찾는다. 같은 ID·같은 내용은 최신 영수증 또는 최초 거절을 반환한다. 같은 ID·다른 내용은 `command_id_conflict`다. 이전 거절을 덮어쓰지 않는다.
2. 새 요청은 지도·지점, 현장 준비와 승인, 소유권 순서로 검사한다. 현장 준비와 점유는 따로 검사한다. 준비됐지만 점유 중이면 `owner_busy`다. A는 거절도 저장하고, 접수하면 명령과 목표 식별자를 영속화한 후에만 D에 전달한다. 별도 대기열은 없다. 동시 요청도 한 건만 점유한다.
3. 접수 시 저장한 거절은 같은 ID 조회에도 같은 HTTP 상태와 사유를 반환한다. 취소 거절은 원래 이동 영수증을 변경하지 않는다. 503은 확정 거절로 저장하지 않는다.
4. E는 송신 전 ID를 보관한다. 응답이 불확실하면 먼저 기존 ID를 조회한다. 404나 연결 복구만으로 목표 부재를 추정하지 않는다. 결과가 확정되고 사용자가 다시 조작할 때만 새 ID를 발급한다.
5. 최초 요청이 유실돼 계속 404라면 A가 현장 정지와 D의 활성 목표·지연 송신 부재를 확인하고 E와 미전송 내역을 대조한다. 담당자가 명시적으로 종결하면 A는 같은 장부에서 **기록이 아직 없는 경우에만** 해당 ID를 영속 차단한다. 이후 그 ID의 등록·조회·취소에는 `409 retired_command`를 반환한다. E는 미접수 종결로 표시하고 늦은 요청으로 출발하지 않는다. 확인 중 접수 기록이 생겼다면 원래 명령의 복구 절차를 따른다. 브라우저에서 강제 해제할 수 없다.

## 4. 개발과 인수 확인

- **E** · [기존 MOCK](../experiments/classroom_prep/operator/README.md)의 13개 사례를 재사용한다. 기존 5개 영수증 필드에 HTTP용 `revision`을 추가하고, 예제의 `rejected`를 위 HTTP 오류로 변환한다. 새 context·취소·지연 상태는 별도 MOCK 응답으로 보완한다. 기존 물류 클라이언트가 404를 입력 오류로 분류하므로 무적재 조회·취소에서는 404를 별도로 처리한다. 기존 물류 화면의 인계 잠금은 유지한다.
- **A·D** · [주행 인수인계](INTEGRATION_A_D_HANDOFF.md)에 따라 A가 명령을 내부 미션·단계·계획 버전·시도 ID와 목표 UUID에 연결한다. S1에는 비어 있지 않은 단계 ID가 필요하다. D의 접수와 실제 목표 수락을 구분하고 목표 수락을 먼저 확인한 뒤 전체 컨텍스트 일치, 증가한 `event_seq`, Nav2 `SUCCEEDED`, `nav2_error_code == 0`을 모두 만족해야 도착으로 인정한다. 지도·지점 버전은 양쪽에서 별도 대조한다.
- **연동 전 확인** · 중복 클릭 1회 처리, 구버전 지도 거절, 늦은 응답 무시, 연결 단절 후 원래 ID 조회, 취소 중복·경합, 재시작 시 REVIEW, 별도 HOME 요청을 검증한다. 승인·정지 확인이 없거나 물류가 점유 중일 때 새 목표 송신은 0건이어야 한다.
- **REAL 보류** · 인증된 관제 연결, 현장 정지 수단과 감독, C·D 준비 신호·신선도, 지도 버전, 취소·통신 단절·복구 절차는 A·C·D·E가 검토한다. 접수 직전과 D 송신 직전에 A가 조건을 다시 확인한다. 확인할 수 없는 조건은 거부한다. [실차 검증 단계](SIM_TO_REAL.md)를 거쳐 별도로 승인한다.
