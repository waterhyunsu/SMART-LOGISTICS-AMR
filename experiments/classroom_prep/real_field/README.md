# 강의실 REAL 정지 관측과 Nav2 목표 전달

강의실 PC에서 A가 사용하는 시험용 FastAPI 서버다. 기본 모드는 정지 관측과 경로 계산만 제공한다. 별도 목표 전달 모드는 주행 담당 프로그램이 연결됐을 때에만 사용한다. 적재함과 E 관제는 조작하지 않는다. 장치 설정, 지도, 좌표, 인증값, 원본 기록은 저장소 밖에 둔다.

## 기본 모드 연결 순서

1. 현장 관측 프로그램에서 `FieldSession()`을 만들고 `with serve(session) as (port, token)` 범위 안에서만 사용한다. 매번 새 루프백 포트와 임시 인증값을 사용한다. 클라이언트는 같은 PC에서 `Authorization: Bearer <token>`을 보낸다. 인증값은 기록하지 않는다.
2. ROS 노드에서 `PlanPair(node, session, free_cell)`을 만든다. `free_cell(x, y)`는 비공개 지도의 좌표가 알려진 자유 셀에 속할 때만 참을 반환한다. ROS 시각, AMCL, TF, 지도와 센서가 유효한지는 관측 프로그램이 확인한다. `targets`는 해당 회차의 HOME·S1·S2에 대한 지도 좌표계의 (x, y, yaw)다. 다섯 지점을 준비한 경우에만 `FieldSession(five_points=True)`와 G1·G2를 포함한 좌표 묶음을 사용한다. 임시 지점을 실측 확정본으로 저장하지 않는다.
3. 검증된 새 스캔마다 `session.observe(누적_스캔_수, 누적_근접_프레임_수, 계획_가능_여부)`를 호출한다. 입력 이상이나 계획 서버 이탈 시에는 계획 가능 여부를 거짓으로 둔다. 갱신 간격 500ms 이상이면 이전 요청과 결과를 폐기한다. 근접 반사는 그대로 집계한다. 계획 가능 여부로 기체 주행을 승인하지 않는다.
4. 같은 ROS 실행 루프에서 `pair.step(stamp, targets, inputs_ready)`을 호출한다. 오류, 응답 만료 또는 입력 단절 시 해당 시험을 끝내고 서버를 닫는다. 자동 재시도하지 않는다.

| 요청 | 동작 |
|---|---|
| `GET /v1/field/status` | 센서 갱신, 근접 프레임 수, 계산 상태와 마지막 요청 결과를 반환한다. `motion_authorized`는 항상 거짓이다. |
| `POST /v1/field/preview/{target}` (S1·S2, 확장 시 G1·G2 포함) | 본문이나 쿼리 없이 임시 지점을 선택한다. 202는 경로 계산 접수다. 중복 진행이나 준비 전에는 409로 거절한다. |

응답 ID가 요청 ID와 같은 결과만 사용한다. 두 번의 `ComputePathToPose` 중 가는 편은 실시간 위치에서 시작하고 돌아오는 편은 임시 목적지에서 출발하도록 명시한다. 두 계획 모두 성공하고 경로점이 지도 안의 알려진 자유 셀이며 끝점 차이가 8cm 이내여야 길이를 반환한다. 로봇 외곽 전체의 통과 여유와 실제 도착 오차는 별도 측정이 필요하다.

## 목표 전달 모드

`serve(session, navigation=owner)`에서만 다음 경로를 연다. 기본 모드와 같은 임시 루프백 인증을 사용하고 경로 미리보기 요청은 막는다. 미리보기의 `motion_authorized`는 주행 허가에 사용하지 않는다.

| 요청 | 동작 |
|---|---|
| `GET /v1/navigation/context` | 모드, 지도 버전, 다음 지점과 준비 상태 확인 |
| `POST /v1/navigation/commands` | `command_id`, `waypoint_id`, `map_revision`만 접수한다. 동일 요청은 기존 접수 결과를 반환한다. |
| `GET /v1/navigation/commands/{command_id}` | 해당 명령의 현재 상태 확인 |
| `POST /v1/navigation/commands/{command_id}/cancel` | 해당 시도의 구동 권한 철회와 목표 취소 요청. 최종 정지 증거를 기다린다. |

1. [FieldNavigation](navigation.py)에 전용 영속 DB, 지도·지점 버전, [FieldFiles(map_yaml, waypoints, pair, d_report)](destinations.py), [Nav2Transport](nav2_transport.py)와 독립 정지 감시가 있는 드라이버를 전달한다. `pair`는 [prepare_pair --files](../map/README.md)로 만든 새 폴더다. D의 결과, 원본 세 파일의 해시, 버전을 재대조한다. HOME·S1 또는 HOME·S1·S2·G1·G2 전체만 받는다. B의 비교용 입력은 계속 HOME·S1이며 D의 검사와 버전에는 모든 지점이 포함된다. 모든 중심 간 거리는 0.16m 초과, 기본 드라이버에서는 HOME에서 각 지점까지 직선은 0.90m 이하, 방향은 ±π rad 이내여야 한다. 하나라도 벗어나면 목표 전달 모드는 열리지 않는다. 좌표 사전은 `bench=True`에서만 허용한다.
2. 한 ROS 실행 루프가 최신 관측을 `owner.step(observation)`으로 계속 전달한다. `Observation.odom_gid`에 유일한 오도메트리 발행자의 GID를 바이트로 담는다. 같은 실행 루프의 수신 콜백에서 새 표본마다 `owner.odometry(msg, bytes(info.publisher_gid))`를 한 번 호출한다. 현재 시각은 `use_sim_time=false`인 PC의 시스템 시각(ns)과 단조 시각(s)을 따로 사용한다. 실제 사용 중인 지도 버전, 시각 상태(`clock_ok`), 물류 점유, 출발 위치, 현장 승인, 제동·단절 시험 근거, 통행 여유, 장치 상태는 HTTP로 설정할 수 없다. 관측의 가장 오래된 입력이 180ms 이상이면 유효하지 않다. 송신 직전에도 재확인한다.
3. 현장에서 한 구간만 `owner.grant(command_id, waypoint_id)`로 허용한다. 2초 내 접수와 송신 검사를 마쳐야 한다. 드라이버의 `bind(goal_id, status_gid)`는 목표 UUID와 Nav2 상태 발행자를 예약한다. 자체 모터 승인은 별개다. 취소 시 `revoke`는 HTTP 스레드에서도 즉시 잠글 수 있어야 한다. 실제 취소 송신은 ROS 루프에서 처리한다.
4. 선택한 목적지 성공 후 새로운 정지 관측, 남은 목표·송신 부재, 위치 오차 8cm 이내와 방향 오차 0.10rad 이내를 확인하고 `release`가 성공해야 HOME 요청을 허용한다. HOME은 새 ID와 별도 승인이 필요하다. 이 수치는 시험 설계값이다. 유실이나 재시작으로 생긴 미확인 상태는 자동 재전송하지 않는다. 늦은 수락에 대한 취소 처리를 위해 계속 관측하고 종료 시 `owner.close()`를 호출한다.

**종료 판정** — 최종 결과를 받은 즉시 구동 권한을 철회한다. 2초 안에 해당 목표의 새 양륜 정지, 하위 목표 종료, 송신 대기 없음이 모두 들어와야 한다. 그 뒤 [정지 관측](../../../ros2_ws/src/mission_manager/mission_manager/stop_window.py)을 새로 시작한다. 원본 시각과 수신 시각 모두 2초 이상, 최소 10개 표본을 요구하며 지연과 간격은 180ms 미만이다. 총 확인 기한은 결과 수신 후 6초다. 확인 중 추가 주행 권한이 생기지 않는다. 하위 목표나 예약 송신이 다시 나타나거나, 발행자·결과가 변경되거나, 기한이 지나면 검토 잠금을 유지한다. 확인 중 새 취소 요청은 거절한다.

`driver.release`는 같은 목표 UUID와 Nav2 상태 발행자에 대해 0 쓰기 응답 이후의 양륜 정지 근거를 별도로 확인해야 한다. A는 D의 명시적인 미전송·하위 종료 확인도 요구한다. 오도메트리나 속도 토픽의 침묵만으로 이를 추론하지 않는다. 상태 조회와 드라이버 응답 중 만료된 근거는 사용할 수 없다. 정지 요청 호출에서 예외가 나면 검토 잠금 상태로 다음 실행 주기에 정지 처리를 재시도한다. Nav2 전송 계층이 이미 수락 또는 취소 결과 유실을 보고한 경우에는 같은 목표를 다시 보내지 않는다. 정지 기준은 격리 시험용이며 실기 보정이 남았다.

DB는 모드와 지도·지점 버전별로 분리한다. 식별값이 없거나 다른 기존 장부를 재사용하지 않는다. 목적지 도착 확정 후 재시작하면 다음 목적지는 HOME으로 유지하되 새 위치·정지 관측과 승인을 요구한다. 진행 중 재시작은 검토 잠금을 유지한다. DB 삭제로 해제하지 않는다.

실기 연결 전에는 [연속 구동 감시기](../../command_watchdog/continuous/README.md)와 D의 실제 목표·속도·정지 관측을 잇는 현장 드라이버가 필요하다. 현재 저장소의 시험용 드라이버는 장치에 연결되지 않는다. 이 모드를 기본 브링업으로 시작하지 않는다.

## 거리·시간 한도 사전 검증

[BudgetBench](budget_bench.py)는 다섯 지점의 장거리 시험을 위한 메모리 수신기다. `bench=True`에서 **같은 BudgetBench 객체**를 드라이버와 전송 계층 양쪽에 전달할 때만 별도 장부를 열고 HOME → S1 → S2 → G1 → G2 → HOME 순서로 한 지점씩 접수한다. ROS·모터 출력은 없다. 기존 드라이버는 직선 0.90m와 기본 결과 대기 105초를 유지한다. 별도 [PlannedDriver](planned_driver.py)는 구간별 최초 계획의 거리·시간 한도를 [LegMonitor](budget_bench.py), Nav2 결과 대기, 감시기에서 공유한다. 명시적으로 짧게 지정한 결과 기한은 연장하지 않는다.

1. 현장 역할을 모사하는 로컬 호출자가 `grant(..., plan_id=..., path=...)`로 각 구간의 최초 계획 ID와 지도 좌표계 XY 점열 전체를 고정한다. HTTP에서 계획이나 한도를 받지 않는다. 목표 접수 후 생성된 UUID와 계획 ID는 서로 다른 항목이다. 현재 자세와 첫 경로점, 마지막 경로점과 목표 사이를 각각 8cm 이내로 제한하고 두 연결 선분까지 최초·잔여 경로 길이에 포함한다. [C++ 측 한도](../../command_watchdog/continuous/leg_budget.hpp)에 동일한 길이를 반올림 없이 전달한다. 길이는 0.16m 초과 5m 이하, 거리 한도는 0.90m와 계획 길이의 110% 중 큰 쪽, 시간은 105초에 0.90m 초과분을 0.03m/s로 나눠 초 단위 올림한 값을 더한다.
2. `owner.step(obs, plan=sample)`에 목표 UUID·고정 계획 ID·지도 버전과 함께 현재 남은 경로, 관측 및 명령 누적 거리, 누적 회전량을 전달한다. 상위 관측자가 실제 각도 변화 절댓값의 누적합과 명령 각속도 절댓값의 적분 중 큰 값을 매번 `turn_rad`에 넣는다. 방향을 바꿔도 이전 회전을 차감하지 않는다. 단조 시각을 각각 정수 ns로 환산한 후 이전 표본과 새 표본이 모두 180,000,000ns 미만이고 새 시각이 증가했는지 검사한다. 약 1Hz의 Nav2 재계획 수신과 구분한다. 이전 계획 시각만 다시 찍어서는 안 된다. 지도 검사 콜백은 시작 자세부터 끝점까지 각 선분의 양 끝과 그 사이 전체에서 차체 여유가 확인된 경우에만 참을 반환한다.
3. 구간 중 한도를 키우지 않는다. 두 누적 거리 중 큰 값에 남은 경로와 100ms 예약분을 더해 비교한다. 남은 경로의 최소 시간과 회전 한도도 점검한다. 누락·교체·초과 시 철회하고 REVIEW에 둔다. 도착과 정지 확인 이후에도 다음 목표에는 별도 승인이 필요하다. 실물 구동부와 연결하는 통신, C·D의 실제 정지 검증, 최신 지도 관측 전달은 남은 작업이다.

완료된 비공개 SIM 기록은 `python3 -m experiments.classroom_prep.real_field.budget_trace "$OUT/result.json"`으로 분석한다. 구간별 첫 계획에서 한도를 계산하고 매 재계획과 도착 시점에 대조한다. `first_stop`이 숫자이면 해당 순번 계획에서, `finish`이면 도착 시점에서 한도가 초과됐다. `null`은 기록된 경로와 추정 시간 범위에서 초과를 찾지 못했다는 뜻이다. 이 분석은 각 구간을 독립 평가하며 Gazebo 월드 좌표와 최대 속도로 가감속을 생략한 추정 시간을 쓴다. 잔여 거리는 저장된 지도 좌표계의 경로 길이다. 동시각 AMCL 자세가 없어 월드 좌표와 경로 양 끝을 임의로 잇지 않는다. 명령 적분·관측 갱신 간격·실물 여유는 증명할 수 없다. 실행 승인은 생성하지 않는다.

## 연속 구간을 관제에 연결하는 방법

[현장 서버 구성](field_runtime.py)의 `control_session`은 같은 PC에서 A의 HTTP 서버와 [관제 화면](WEB_HANDOFF.md)을 함께 연다. 외부 접속은 열지 않는다. 두 접속키와 두 장부를 분리한다. 기본값은 저장소의 E 무적재 API를 내부에서 호출한다. E 모듈을 불러오지 못하면 시작하지 않는다. 현장 장치·위치·인증 자료를 모의 입력으로 채우는 실행기는 제공하지 않는다.

| 단계 | 현장 프로그램이 제공할 입력 | 거절·종료 조건 |
|---|---|---|
| 시작 | 전용 비공개 디렉터리, 검증된 `FieldFiles`와 지도 버전, 실제 외곽을 포함한 회전 반경, 비시뮬레이션 노드, 각 발행자 GID와 독립 정지 장치 | 이전 명령 결과가 불명확하면 검토 상태를 유지한다. 메모리 감시기와 좌표 사전은 REAL에 연결할 수 없다. |
| 관측 | [센서와 시각](REPLAY.md), 지도와 정합된 원시 점유 격자, C·D의 독립적인 `Observation` | 센서 순번 누락, 만료, 다른 발행자, 근접점, 불완전한 위치·제동·통신 단절 근거를 거부한다. 4Hz 팽창 비용지도는 180ms 미만 원시 관측을 충족하지 못한다. |
| 준비 | 화면에서 요청을 준비하고 현장에서 `pending()`의 명령 ID·지점·버전을 확인한다. `planner_status_gid`를 제공한 구성은 `begin_plan`과 `poll_plan`으로 현재 자세부터 경로를 구한다. | 계획 전용 UUID를 한 번만 사용한다. 포기한 요청의 계획을 다른 지점에 사용할 수 없다. 주행 권한은 생성되지 않는다. |
| 승인 | 운영자가 같은 요청의 원본 경로와 여유를 확인한 경우에만 로컬 `approve`를 사용한다. 외부 계획자 구성에서는 요청에 귀속된 원본 Path와 발행자를 별도로 전달한다. | 계획·위치·지도 검사 후 승인하고 HTTP 응답은 비동기로 처리한다. 경로 원본이 이미 만료된 경우 시각을 덮어쓰지 않는다. |
| 속도 경로 | 세션 동안 최종 `/cmd_vel` 발행자는 `collision_monitor` 하나, 타입은 `geometry_msgs/msg/TwistStamped`로 한정한다. | 승인·발송·관측마다 검사한다. 발행자 교체나 도킹 서버의 직접 발행도 거부한다. 메시지마다 출처와 목표를 확인하는 절차는 별도다. |
| 진행 | `sensor`를 수신마다 호출한다. 같은 기체 시각의 세 표본이 모여 `paired_ready()`가 참일 때마다 한 번 `step`을 호출한다. `Issued`는 같은 목표에 귀속된 실제 명령 관측이다. | 최초 송신 전 0 관측이 필요하다. 진행 중 새 발행 순번 누락·갱신 중단·관측 이상·남은 거리 초과가 발생하면 철회한다. 0 이후 다시 움직이려면 이전 구간을 먼저 종료한다. |
| 종료 | 하위 목표와 전송 대기 종료, 새 정지 관측, [독립 감시기](../../command_watchdog/continuous/README.md)의 0 쓰기 응답 이후 양륜 정지를 대조한다. | 결과 직전 위치 급변, 늦은 비영 명령, 불완전한 종료 근거는 자동 복귀를 막는다. 도착 후 HOME은 별도 요청이다. |

운영자가 경로를 확인하는 동안 기존 표본이 만료될 수 있다. 내장 계획기를 사용할 때는 `approve_after_recheck`로 원래 요청과 경로에 한해 한 번 더 계획 계산을 요청할 수 있다. `poll_recheck`는 새로운 계획 UUID로 받은 모든 경로점의 좌표가 동일하고, 결정 후 2초가 지나지 않았으며, 새 표본과 점유 검사가 유효할 때만 제출한다. 다르면 폐기하고 새 요청으로 시작한다. 이전 시각을 갱신하거나 주행 요청을 재전송하지 않는다.

세션을 닫을 때 전송한 목표의 수락 응답이 늦을 수 있다. `Nav2Transport.retire` 이후에도 ROS 실행기를 유지해 같은 UUID에 한해 취소하도록 한다. 취소 요청만으로는 종료나 정지를 확정할 수 없다.

`reserve_logistics`와 `finish_logistics`는 A 내부에서만 사용한다. HOME에서 새 정지 관측과 물류 작업의 종료 대조를 요구한다. 무적재 목표 승인·접수와 물류 점유를 같은 장부에서 배타적으로 처리한다. 실물 인계나 주문 실행을 누르는 기능은 이 화면에 없다.

### 재현

Jazzy와 빌드한 프로젝트 환경, 테스트용 Python 의존성을 준비한다. 다음 두 명령은 각각 임의의 격리 도메인에서 실행한다. 서버와 관제 화면의 주소는 로컬 전용이다.

```bash
python3 -m experiments.classroom_prep.real_field.bench_continuous --interrupt
python3 -m experiments.classroom_prep.real_field.bench_continuous
# 선택 계측. 느린 호출과 다른 프로세스 지연 및 Python GC 구간을 대조한다.
python3 -m experiments.classroom_prep.real_field.bench_continuous --timing
```

통합 관제 시험에서는 저장소의 `web_control` 경로를 `PYTHONPATH` 앞에 추가하고 `WEB_CONTROL_NO_APP=1`과 `--with-e`를 사용한다. [BENCH](bench_continuous.py)는 실제 Jazzy bt_navigator를 실행한다. 합성 지점을 잇는 계획 응답과 FollowPath 수신기를 사용하며, 실제 속도 토픽이나 직렬 장치를 열지 않는다. 가상 장치의 50ms 단위 거리·시간과 PC에서 측정한 응답 간격을 구분한다. [별도 강의실 SIM](../../nav2_guard_sim/README.md)은 물리 엔진과 다른 속도 설정을 사용한다.

**현장 연결 전 확인** — PC와 기체 사이에 인증된 시각 질의·응답, 목표별 발행자와 명령 순번, 장치 시각과 소유자 시각의 대응이 필요하다. 기존 v5와 새 감시기를 같은 포트에 동시에 연결하지 않는다. 독립 감시기는 PC 또는 주기 입력이 사라져도 직접 정지해야 한다. 이 코드에는 실물 SDK 연결과 기체의 자동 실행 설정이 없다. 실측 지도·지점과 무선 단절·바닥 제동 증거를 확인하기 전에는 실차 시험을 시작하지 않는다.

## A·E 서버 연결 준비

[FieldTransport](control_transport.py)는 E의 `HttpNavigationClient`에 주입하는 선택형 서버 간 연결이다. 같은 PC의 해당 포트에서 네 가지 API만 허용한다. 제출·조회·취소 각각의 직전에 인증한 context로 A의 모드와 지도 버전을 대조한다. 이동 중 ready=false여도 동일 명령 조회·취소는 가능하다. 응답 유실 뒤 임의 재전송은 하지 않는다. 토큰은 브라우저, URL, 저장소에 넣지 않는다. 승인되지 않은 요청, 인증 만료, 불확실한 결과는 자동으로 재전송하지 않는다.

```python
# E 서버 프로세스 안에서만 구성한다. 연결 시험 모드는 BENCH다.
transport = FieldTransport(port, token, mode="BENCH", revision=expected_revision)
client = HttpNavigationClient(transport.base_url, transport=transport)
# 종료 시 await client.stop()
```

HOME에서 선택 가능한 목적지를 표시하고 현장 승인 이후에는 승인된 지점 하나만 노출한다. 이동 중에는 새 목적지를 비우고 활성 명령을 조회한다. 복귀 출발점은 직전 도착이 확정된 지점이며 HOME 도착으로 한 회차가 끝난다. 지점 간 연속 이동이나 자동 복귀는 제공하지 않는다.

**현장 연결 전 합의** — E가 저장한 명령 ID·지점·버전을 A 현장 담당자가 확인한 후 같은 ID로 한 구간을 승인해야 한다. E의 MOCK 화면은 REAL을 잠근다. 별도 A 화면에서 사전 요청 ID와 승인 후 접수, 점유 잠금을 시험했다. E의 현장 사용자 인증, 실제 물류 실행 및 실물 적재 확인은 별도 통합 대상이다. 승인 API는 웹에 열지 않는다. 실제 단말과 현장 토큰을 사용하는 배포는 보류한다.

## 시각 진단

`clock_report.assess(source, echo)`는 같은 회차의 PC 송신기와 기체 응답기 요약을 읽는다. 실제 제어 토픽을 사용하지 않는다. 미래 시각, 지연, 왕복 누락, 역순과 중복을 구분한다. 기체 시계에서 PC 시계를 뺀 값의 추정 범위는 각 패킷의 `[t3−t4, t2−t1]` 교집합이다. t1~t4는 PC 송신, 기체 수신, 기체 회신, PC 수신 시각이다. 교집합이 없으면 일정한 시계 차이를 가정하지 않는다. 서버의 동기화 표시와 실제 패킷 수신 시각을 함께 확인한다.

## 검사

저장소 루트에서 C++17(g++), FastAPI, Uvicorn, httpx 0.27 이상, PyYAML, Pillow, pytest와 ROS 2 Jazzy, nav2_msgs, nav2_bt_navigator가 설치된 환경으로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/mission_manager:$PYTHONPATH"
python3 -m pytest -q experiments/classroom_prep/real_field
timeout 48s python3 -m experiments.classroom_prep.real_field.bench_navigator
timeout 95s python3 -m experiments.classroom_prep.real_field.bench_navigator --all-targets
```

기본 BENCH 검사는 별도 로컬 도메인과 이름공간에서 Jazzy `bt_navigator`에 HTTP로 접수한 S1과 별도 HOME 목표를 보낸다. 모의 플래너와 `FollowPath` 수신기가 경로를 접수한다. 별도 장부에서는 S1 도중 같은 취소를 두 번 보내고 하위 취소와 정지 확인 이후의 `CANCELED`를 검사한다. 종료 때마다 같은 UUID·GID를 [C++ 메모리 시험](../../command_watchdog/continuous/README.md)에 전달해 0 쓰기 응답과 이후의 양륜 표본을 대조한다. 메모리 시험은 독립 합성 시계에서 한 번씩 재생한다. 좌표, 오도메트리와 장치 입력은 모두 합성한다. 속도 제어기나 실차에 연결하지 않는다. BENCH의 ARRIVED는 실차 도착 근거로 사용할 수 없다. 현장에서는 [실차 인수 기록](../../FIELD_HANDOFF.md)을 따른다.


`--all-targets`는 합성 지점 네 곳에 대해 각각 새 장부로 한 번씩 왕복하고 S1 취소 1회를 확인한다. `--draft "$map_yaml" "$draft"`는 같은 격리 환경에서 원본과 대조한 짧은 지점 후보를 사용한다. 두 옵션 모두 실제 경로를 계획하지 않는다. Nav2에 전달된 좌표와 방향, 명령·종료 상태를 검증한다. 거리가 긴 배치는 [지도 계획 전용 검사](../map/README.md)로 확인한다.

## 실패·정지·진행 관측을 분리해서 재현하기

Jazzy 빌드 후 위 검사 환경에서 실행한다. D의 관측기와 C++ 도구는 아래 선택 검사에만 필요하다.

```bash
export PYTHONPATH="$PWD/ros2_ws/src/amr_navigation:$PYTHONPATH"
python3 -m experiments.classroom_prep.real_field.bench_navigator --abort
MOVEIT_GID_BENCH=1 python3 -m pytest -qs experiments/classroom_prep/real_field/test_gid_bench.py
python3 -m pytest -q experiments/classroom_prep/real_field/test_progress.py
```

- **실패 주입**은 합성 FollowPath 서버가 진행 실패를 반환하게 한다. 상위 NavigateToPose와 하위 FollowPath의 서로 다른 UUID, 양쪽 ABORTED, 합성 양륜 정지 뒤 서버 FAILED, 동일 요청과 재시작 후 재출발 0건을 확인한다. 이 경우의 의도한 목표 실패와 프로세스 비정상 종료를 구분한다.
- **발행자 검사**는 전용 로컬 도메인 88의 임의 이름공간에서만 동작한다. CMake와 rclcpp로 임시 빌드한 수신기가 같은 메시지에서 읽은 GID와 직렬화 본문을 전용 소켓으로 넘긴다. Python은 경로별 단독 발행자와 대조한 뒤 D의 관측기 콜백 13개에 연결한다. 이름이 같은 발행자 교체·식별값 누락·0 뒤 비영 입력은 REVIEW를 유지한다. 합성 주행 입력만 사용한다. 여러 송신자가 있는 실제 Nav2 경로의 허용 목록과 각 발행자의 역할은 현장에서 확인해야 한다.
- **진행 관측**은 [progress.py](progress.py)의 ProgressObserver에 목표·계획·지도 버전과 첫 경로·목표를 고정한다. 첫 정지 표본과 실제 재계획 시에만 PlanUpdate를 넣는다. 각 ProgressFrame은 같은 단조 시계에서 시간순으로 짝을 이룬 원본 오도메트리, 발행 명령, 해당 시각의 지도상 위치를 요구한다. 별도 누적 거리와 회전 절댓값, 현재 위치에서 남은 경로를 계산한다. sample 결과는 None인 경우까지 그대로 owner.step의 plan에 넣는다. 누락·모호한 경로·시각 역행을 발견한 뒤 같은 관측기를 다시 사용하지 않는다.
- 진행 검사의 1Hz 경로와 20Hz 표본은 합성 조건이다. 실제 비동기 스트림 짝짓기, 위치 정합, 지도 여유 검사와 기체 응답은 확인하지 않았다. 현장 v5와 운영 서버의 제한은 유지한다.

### BENCH 지연 판독

`--timing`은 별도 프로세스에서 5ms 간격으로 단조 시계를 확인한다.
50ms 이상 걸린 실행기 호출과 관측 처리마다 독립 측정의 공백(15ms 초과 또는 시계 차이 변화 2ms 초과) 및 GC 구간과 겹친 최장 시간을 출력한다.
겹침은 같은 시간대에 지연이 있었음을 뜻한다. 원인이 같다는 증거나 중단 무효화 근거로 사용하지 않는다.
계측 없이 같은 조건으로도 실행하고, 출력된 최종 상태와 프로세스 종료 코드를 함께 확인한다.
