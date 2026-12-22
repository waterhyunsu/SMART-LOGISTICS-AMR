# 강의실 REAL 정지 관측과 Nav2 목표 전달

강의실 PC에서 A가 사용하는 시험용 FastAPI 서버다. 기본 모드는 정지 관측과 경로 계산만 제공한다. 별도 목표 전달 모드는 주행 담당 프로그램이 연결됐을 때에만 사용한다. 적재함과 E 관제는 조작하지 않는다. 장치 설정, 지도, 좌표, 인증값, 원본 기록은 저장소 밖에 둔다.

## 기본 모드 연결 순서

1. 현장 관측 프로그램에서 `FieldSession()`을 만들고 `with serve(session) as (port, token)` 범위 안에서만 사용한다. 매번 새 루프백 포트와 임시 인증값을 사용한다. 클라이언트는 같은 PC에서 `Authorization: Bearer <token>`을 보낸다. 인증값은 기록하지 않는다.
2. ROS 노드에서 `PlanPair(node, session, free_cell)`을 만든다. `free_cell(x, y)`는 비공개 지도의 좌표가 알려진 자유 셀에 속할 때만 참을 반환한다. ROS 시각, AMCL, TF, 지도와 센서가 유효한지는 관측 프로그램이 확인한다. `targets`는 해당 회차의 HOME·S1·S2에 대한 지도 좌표계의 (x, y, yaw)다. 임시 지점을 실측 확정본으로 저장하지 않는다.
3. 검증된 새 스캔마다 `session.observe(누적_스캔_수, 누적_근접_프레임_수, 계획_가능_여부)`를 호출한다. 입력 이상이나 계획 서버 이탈 시에는 계획 가능 여부를 거짓으로 둔다. 갱신 간격 500ms 이상이면 이전 요청과 결과를 폐기한다. 근접 반사는 그대로 집계한다. 계획 가능 여부로 기체 주행을 승인하지 않는다.
4. 같은 ROS 실행 루프에서 `pair.step(stamp, targets, inputs_ready)`을 호출한다. 오류, 응답 만료 또는 입력 단절 시 해당 시험을 끝내고 서버를 닫는다. 자동 재시도하지 않는다.

| 요청 | 동작 |
|---|---|
| `GET /v1/field/status` | 센서 갱신, 근접 프레임 수, 계산 상태와 마지막 요청 결과를 반환한다. `motion_authorized`는 항상 거짓이다. |
| `POST /v1/field/preview/S1` 또는 `S2` | 본문이나 쿼리 없이 임시 지점을 선택한다. 202는 경로 계산 접수다. 중복 진행이나 준비 전에는 409로 거절한다. |

응답 ID가 요청 ID와 같은 결과만 사용한다. 두 번의 `ComputePathToPose` 중 가는 편은 실시간 위치에서 시작하고 돌아오는 편은 임시 목적지에서 출발하도록 명시한다. 두 계획 모두 성공하고 경로점이 지도 안의 알려진 자유 셀이며 끝점 차이가 8cm 이내여야 길이를 반환한다. 로봇 외곽 전체의 통과 여유와 실제 도착 오차는 별도 측정이 필요하다.

## 목표 전달 모드

`serve(session, navigation=owner)`에서만 다음 경로를 연다. 기본 모드와 같은 임시 루프백 인증을 사용하고 경로 미리보기 요청은 막는다. 미리보기의 `motion_authorized`는 주행 허가에 사용하지 않는다.

| 요청 | 동작 |
|---|---|
| `GET /v1/navigation/context` | 모드, 지도 버전, 다음 지점과 준비 상태 확인 |
| `POST /v1/navigation/commands` | `command_id`, `waypoint_id`, `map_revision`만 접수한다. 동일 요청은 기존 접수 결과를 반환한다. |
| `GET /v1/navigation/commands/{command_id}` | 해당 명령의 현재 상태 확인 |
| `POST /v1/navigation/commands/{command_id}/cancel` | 해당 시도의 구동 권한 철회와 목표 취소 요청. 최종 정지 증거를 기다린다. |

1. [FieldNavigation](navigation.py)에 전용 영속 DB, 지도·지점 버전, [FieldFiles(map_yaml, waypoints, pair, d_report)](destinations.py), [Nav2Transport](nav2_transport.py)와 독립 정지 감시가 있는 드라이버를 전달한다. `pair`는 [prepare_pair --files](../map/README.md)로 만든 새 폴더다. D의 결과, 원본 세 파일의 해시, 버전을 재대조한다. HOME과 S1 사이 직선거리 0.16m 초과 0.90m 이하, 방향은 ±π rad 이내인 단일 구간 시험용이다. 좌표 사전은 `bench=True`에서만 허용한다.
2. 한 ROS 실행 루프가 최신 관측을 `owner.step(observation)`으로 계속 전달한다. 실제 사용 중인 지도 버전, 시각 상태(`clock_ok`), 물류 점유, 출발 위치, 현장 승인, 제동·단절 시험 근거, 통행 여유, 장치 상태는 HTTP로 설정할 수 없다. 관측의 가장 오래된 입력이 180ms 이상이면 유효하지 않다. 송신 직전에도 재확인한다.
3. 현장에서 한 구간만 `owner.grant(command_id, waypoint_id)`로 허용한다. 2초 내 접수와 송신 검사를 마쳐야 한다. 드라이버의 `bind(goal_id, status_gid)`는 목표 UUID와 Nav2 상태 발행자를 예약한다. 자체 모터 승인은 별개다. 취소 시 `revoke`는 HTTP 스레드에서도 즉시 잠글 수 있어야 한다. 실제 취소 송신은 ROS 루프에서 처리한다.
4. S1 성공 후 새로운 정지 관측, 남은 목표·송신 부재, 위치 오차 8cm 이내와 방향 오차 0.10rad 이내를 확인하고 `release`가 성공해야 HOME 요청을 허용한다. HOME은 새 ID와 별도 승인이 필요하다. 이 수치는 시험 설계값이다. 유실이나 재시작으로 생긴 미확인 상태는 자동 재전송하지 않는다. 늦은 수락에 대한 취소 처리를 위해 계속 관측하고 종료 시 `owner.close()`를 호출한다.

DB는 모드와 지도·지점 버전별로 분리한다. 식별값이 없거나 다른 기존 장부를 재사용하지 않는다. S1 도착 확정 후 재시작하면 다음 목적지는 HOME으로 유지하되 새 위치·정지 관측과 승인을 요구한다. 진행 중 재시작은 검토 잠금을 유지한다. DB 삭제로 해제하지 않는다.

실기 연결 전에는 [연속 구동 감시기](../../command_watchdog/continuous/README.md)와 D의 실제 목표·속도·정지 관측을 잇는 현장 드라이버가 필요하다. 현재 저장소의 시험용 드라이버는 장치에 연결되지 않는다. 이 모드를 기본 브링업으로 시작하지 않는다.

## 시각 진단

`clock_report.assess(source, echo)`는 같은 회차의 PC 송신기와 기체 응답기 요약을 읽는다. 실제 제어 토픽을 사용하지 않는다. 미래 시각, 지연, 왕복 누락, 역순과 중복을 구분한다. 기체 시계에서 PC 시계를 뺀 값의 추정 범위는 각 패킷의 `[t3−t4, t2−t1]` 교집합이다. t1~t4는 PC 송신, 기체 수신, 기체 회신, PC 수신 시각이다. 교집합이 없으면 일정한 시계 차이를 가정하지 않는다. 서버의 동기화 표시와 실제 패킷 수신 시각을 함께 확인한다.

## 검사

저장소 루트에서 FastAPI, Uvicorn, pytest와 ROS 2 Jazzy, nav2_msgs, nav2_bt_navigator가 설치된 환경으로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/mission_manager:$PYTHONPATH"
python3 -m pytest -q experiments/classroom_prep/real_field
timeout 32s python3 -m experiments.classroom_prep.real_field.bench_navigator
```

마지막 검사는 별도 로컬 도메인과 이름공간에서 실제 Jazzy `bt_navigator`와 목표 수신만 확인하는 모의 플래너를 사용한다. 좌표, 위치와 정지 관측은 합성한다. 속도 제어기나 실차에 연결하지 않는다. BENCH의 ARRIVED는 실차 도착 근거로 사용할 수 없다. 현장에서는 [실차 인수 기록](../../FIELD_HANDOFF.md)을 따른다.
