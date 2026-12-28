# E 관제·직원 화면 인수인계 전 점검

2026-12-28 · A 임시 점검 · UTM ARM64 / Jazzy · 실차와 공용 PC 미접속

**먼저 할 일은 PC와 직원 화면에 미하역 알림을 표시하는 것이다.** A의 알림 필드가 E 서버를 통과하는 것까지 확인했다. 인수인계 파일이 도착하면 같은 작업이 이미 있는지 먼저 대조한다.

## 확인 범위

- main `621ca83`과 #69 `0f35d19`의 `web_control/` 차이는 없다. 해당 경로의 마지막 변경은 `7a029f4`이다. 연주님의 미제출 변경과 실제 운영 버전은 [미확인]이다.
- [E 메인 앱](../web_control/app/main.py)은 MOCK과 SIM만 허용한다. 주문·인계 요청을 SQLite에 먼저 남기고 응답 유실 시 같은 ID로 대조한다. 미션 상태와 인계 승인은 A가 결정한다.
- #69의 [현장 관제 초안](../experiments/classroom_prep/real_field/WEB_HANDOFF.md)은 같은 PC에서 무적재 한 구간 요청에 E의 내부 API를 재사용한다. 이 경로에는 E의 물류 화면이나 휴대폰 접속 기능이 없다. 이번 점검에서 현장 서버를 실행하지 않았다.

| 사용자 동작 | 확인한 구현 | 인수 후 확인할 항목 |
|---|---|---|
| PC 관제 `/` | [app.js](../web_control/static/app.js)에서 주문, 운행 요청, 두 칸 상태, 인계와 이력 표시. `/api/events.csv`로 기록 내려받기 | 60초 지원 요청, 목적지와 칸 번호, 재연결 후 알림 해제 |
| 직원 `/handoff` | [handoff.js](../web_control/static/handoff.js)와 [공통 판정](../web_control/static/common.js)에서 지정 칸 확인, 응답 미확인·복구 대기, SIM 재적재 후 재출발 처리 | 30초 직원 안내, 하역 후 확인 대기, 실물 휴대폰 가로 가독성 |
| 무적재 `/navigate` | [navigation.py](../web_control/app/navigation.py)의 요청·조회·취소·이력. E 메인 앱에서는 MOCK만 열고 SIM에서는 잠금 | 현장 승인·목표 ID·취소·재시작 대조. 단순 환경변수 변경으로 REAL을 열지 않는다 |
| 가상 센서 `/sensors` | MOCK에서만 두 칸 감지와 미확인 상태를 시험 | 실제 센서 이탈·단절 표시는 별도 현장 검증 |

## 미하역 알림 연결

[계약](../ros2_ws/src/mission_manager/WEB_SIM.md)의 `unloading_alert`는 A의 [모니터](../ros2_ws/src/mission_manager/mission_manager/monitor.html)에 구현돼 있다. 이번 기준 E의 PC·직원 화면에서는 해당 필드를 읽지 않는다.

1. A 응답 `/v1/state`에서 [HttpMissionClient](../web_control/app/http_mission.py)를 거쳐 `/api/state`와 `/ws`의 `a_state.unloading_alert`로 전달된다. E에서 경과 시간을 다시 계산하지 않는다.
2. [초안-팀합의필요] 현재 미션·단계·시도·목적지와 일치할 때만 `target_slot`을 표시한다. `staff`는 30초 직원 안내, `control`은 60초 관제 지원 요청이다. 같은 `alert_id`의 반복 수신으로 알림이 누적되지 않게 한다.
3. 알림이 사라져도 인계 완료를 추정하지 않는다. 센서 단절이나 이전 시도의 알림은 구분하고 기존 확인 버튼의 잠금 규칙을 유지한다. 1·2번 칸을 바꿔 가며 29/30/59/60초, 잘못된 칸, 하역 후 미확인, 재접속, 재시도 중 오래된 알림을 검사한다.

## 오프라인 검증 결과

- [웹 테스트](../web_control/tests)에서 임시 DB, A 대역과 테스트 클라이언트를 사용했다. 일반 163건 통과. 처음 건너뛴 브라우저 32건은 Playwright가 요구한 Chromium 1260 대신 로컬 캐시의 헤드리스 Chromium 1255를 임시 경로로 지정해 32건 모두 통과했다. 총 195개 고유 시험 통과. Starlette TestClient의 httpx 사용 중단 예정 경고가 있었다.
- 별도 전달 시험은 `httpx.MockTransport`로 A 상태에 2번 칸의 `staff`와 `control`을 각각 넣고 SIM 모드 E에 임시 DB를 연결했다. 두 경우 모두 HTTP와 WebSocket에서 알림 객체가 일치했다. 이 시험은 실제 시간 경과나 화면 표시를 검증하지 않는다.
- 재현 시 Jazzy와 빌드된 워크스페이스를 불러오고 E 의존성, Playwright와 호환 Chromium을 준비한다. 저장소 루트에서 아래 명령을 실행한다. 브라우저 미설치 시 건너뜀을 통과로 세지 않는다.

```bash
cd web_control
WEB_CONTROL_NO_APP=1 RUN_MODE=MOCK ROS_AUTOMATIC_DISCOVERY_RANGE=OFF \
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -rs tests
```

## 인수인계 받을 항목

- 기준 브랜치·커밋과 미반영 파일 목록, 변경한 화면과 미해결 오류, 디자인 원본
- 의존성 버전, 서버 시작·종료와 임시 DB 초기화 방법, 환경변수 이름만 담긴 예시
- PC·직원 가로 화면 최신 캡처, 두 칸 인계·응답 유실·재시작 재현 순서, 알림 구현 여부
- 실제 DB, 지도, 좌표, 원본 로그, 접속키는 공개 저장소에 올리지 않는다. 합성 예제로 재현한다.

인수 후 A가 기준 파일과 차이를 먼저 기록하고 격리된 복사본에서 같은 시험을 반복한다. 실제 휴대폰과 실차 연결은 별도 조율 후 진행한다.
