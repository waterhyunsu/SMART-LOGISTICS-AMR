# 단일 목표 연속 속도 판정기

[session.hpp](session.hpp)는 목표 한 건을 시작하고 끝내는 동안 매 감시 주기마다 허용할 속도를 계산한다. 기존 v5 설치본, 1초 단발 규칙, 가상 포트 시험의 제한을 바꾸지 않는다. 이 디렉터리의 코드는 기본 브링업에서 로드하지 않는다.

[ros_input.hpp](ros_input.hpp)는 Jazzy 메시지와 보드 읽기 결과를 검사한다. [driver_cycle.hpp](driver_cycle.hpp)는 장치의 쓰기 잠금을 얻은 뒤 입력을 다시 확인하고 속도를 선택한다. 이전 쓰기 응답은 실제 호출의 성공과 완료 시각으로 결정한다. 쓰기 실패 시 0 전송을 시도하고 잠근다. [leg_worker.hpp](leg_worker.hpp)는 별도 스레드에서 한 목표의 쓰기와 만료를 감시한다. 실제 장치 열기, ROS 구독과 현장 승인 발급은 포함하지 않는다.

## 모터 감시 버전 재개

12월 30일 [설치된 보드 버전과 다음 시험](../../../docs/FIELD_STATUS.md)을 확인한다. OpenCR은 다시 설치하지 않는다. 기체에서 [별도 빌드](live/build_motor_timer.sh)하면 새 비공개 폴더에 `field_owner`와 컴파일 확인용 `live_sdk_bridge`만 만든다. 두 대상에만 `MOVEIT_MOTOR_TIMER`를 정의한다. 기본 v5와 시스템 설정은 유지한다. 빌드 확인은 보드와 ROS 그래프를 열지 않는다.

저장소 루트에서 `TB3_SOURCE`에 [검토한 원본](../stage_driver.py)의 `turtlebot3_node` 디렉터리를 지정한다. 기본은 기체의 Jazzy 설치 SDK다. 별도 SDK를 쓸 때만 `DXL_INCLUDE`에 `dynamixel_sdk/`의 상위 경로, `DXL_LIBRARY`에 같은 빌드의 공유 라이브러리 경로를 둘 다 내보낸다. 기체에 UTM 실행 파일을 복사하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
export TB3_SOURCE="${TB3_SOURCE:?검토한 turtlebot3_node 원본 경로 필요}"
FIELD_OWNER=$(bash experiments/command_watchdog/continuous/live/build_motor_timer.sh) &&
  "$FIELD_OWNER" --build-info
```

출력 `field_owner MOVEIT_MOTOR_TIMER`는 호스트 빌드만 확인한다. 기체의 현재 보드 응답이나 실물 제동은 별도로 확인한다.

### 기체의 #69 기본 센서와 정지 점검

기체에 일부 디렉터리만 복사할 때는 같은 버전의 `experiments/imu_drift/{ros_node,yaw,parked_bias,travel_bias}.py`도 포함한다. 기체의 LDS-02 드라이버는 CP2102를 직접 선택하므로 `ttyUSB0` 하나와 제품 표시를 확인한 뒤 `ros2 run`으로 실행한다. 기본 브링업과 동시에 실행하지 않는다.

**아래 명령은 현장 A·C 확인 후 기체에서만 실행한다.** 라이다가 회전하고 OpenCR을 읽는다. [기체 설정 기록](../../../docs/TURTLEBOT3_BRINGUP.md)에서 확인한 Waffle Pi·LDS-02 조합을 사용한다. 기체의 `ld08_driver` 작업공간을 불러오고 이번 배선과 포트 소유자를 확인한다. `robot.launch.py`, v5, #68, 별도 보드 점검기 및 기존 센서 프로세스는 모두 꺼 둔다. 다른 계정·서비스의 점유는 `fuser`가 놓칠 수 있다. 포트가 다르거나 소유를 확인할 수 없으면 시작하지 않는다.

로컬 정지 확인은 비어 있는 비기본 전용 도메인에서만 수행한다. `ROS_STATIC_PEERS`와 별도 DDS 프로필은 설정하지 않는다.

```bash
export TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-02
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:?이번 시험용 전용 도메인 필요}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST SKIP_DEFAULT_XML=1
python3 -m experiments.command_watchdog.continuous.live.field_sensors --inspect "${FIELD_OWNER:?}"
```

[센서 세션](live/field_sensors.py)은 중복 세션·보드 발행자·점유 중인 포트를 검사하고 `ld08_driver`(`/dev/ttyUSB0`, `base_scan`)와 [기본 보정기](../../imu_drift/ros_node.py)를 한 번씩 시작한다. 두 구독이 준비되면 [정지 점검기](live/inspect_feed.py)가 `field_owner`만 실행한다. 이 프로세스가 `/dev/ttyACM0`을 단독으로 열고 원본 IMU·양륜·배터리와 보정 오도메트리를 발행한다. 모터 명령·승인 채널은 열지 않는다. 종료 시 이 세션의 두 센서만 함께 종료하고 자동 재시작하지 않는다.

- [PC 정지 대조](#강의실-pc와-기체의-정지-연결)는 상대 한 대만 설정한 환경에서 같은 명령 뒤에 `--peer "$CMD_GID" "$STATUS_GID"`를 붙인다. 이번 PC의 `PEER_PINS`를 사용한다. 고정 변환 발행자는 PC 쪽 한 곳만 둔다.
- 정지 기록에서 `streams=6`, `groups`·`scans` 양수, `lock_reports` 전체 일치, `inhibited_reports=0`, 배터리와 차단 사유를 확인한다. `authorized=false`를 유지한다. `blocked=1` 또는 근거 부족이면 주행 보류다.
- 감독 운용은 [전용 부모 프로세스](../../classroom_prep/real_field/field_runtime.py)에서만 연다. `checked_owner(executable)`로 빌드를 확인하고 `with sensor_session(node) as pins:` 안에서 해당 회차의 신뢰한 라이다·보정기 발행자 ID와 대조한다. 보정기는 5초 안에 새 원본 표본을 받아야 하므로 사전 준비를 먼저 끝내고 즉시 단일 장치 세션을 연다. 자동 탐색 결과만으로 승인할 수 없다.
- 전용 빌드의 감독 모드에서는 `tick` 응답 끝에 `armed_input`이 있으면 **이번 구간의 승인 입력을 받을 수 있다**. 잠긴 보드와 호스트가 Nav2의 유효한 0 명령 3개, 최초 기준점 이후 새 양륜 정지 표본 4개, 0 쓰기 응답과 최신 계획·명령을 확인한 경우에만 표시한다. 쓰기 횟수로 명령 수신을 대신하지 않는다. 이 표시는 승인 자체가 아니며 `preflight`·`stop`·`BENCH`에는 붙지 않는다.
- 승인 뒤 실제 0 쓰기와 하트비트의 성공 응답을 확인하면 `/moveit/zero_ack_goal`로 해당 UUID의 경로 추종 계산을 한 번 요청한다. 이 통지에 모터 제어 권한은 없다. 이후 같은 승인 번호의 보드 `ready`가 새로 확인되고 0 쓰기 응답보다 나중에 생성된 명령만 구동기에 전달한다. 기한 연장이나 지난 속도 재생은 없다.
- 보드의 20ms 갱신 주기에 맞춰 직전 읽기가 끝난 뒤 다음 읽기를 시작한다. 대기 중에도 센서와 취소를 확인한다. 기존 시간 제한을 유지하며 보드 시각이 반복되거나 역행하면 중단한다.
- 주행 중 Nav2가 먼저 0을 보냈을 때 `stopping`은 최초 0 쓰기 응답과 시각을 기록한다. 다음에는 철회와 정지 확인만 허용한다. 정지 확인에는 별도로 새 양륜 표본과 보드 잠금이 필요하다. 일시 정지였어도 자동으로 재출발하지 않는다.
- [모터 감시 빌드](../board_interlock/FIRMWARE_BUILD.md#버튼-없는-모터-감시-빌드)는 보드 버튼 대신 같은 회차의 요청 번호를 한 번만 돌려준다. 초기에 속도가 먼저 나오거나 승인이 만료되면 중단한다. 재연결과 복귀에는 새 예약·승인이 필요하다.

### F75의 관측 시각과 판단 시각

전용 `--supervised-f75`에서는 같은 센서 묶음의 가장 오래된 원본 시각과 새 양륜·감독
판단 시각을 함께 전달한다. 격자와 AMCL 보정 기준 표본을 포함한 원본은 180ms 미만,
판단·명령·승인·쓰기 응답은 각각 100ms 미만이다. 약 10Hz 라이다가 한 장을 갱신하는
동안 새 양륜 관측은 여러 번 들어온다. 이전 스캔의 시각을 갱신하거나 다음 바퀴 표본을
대신 만들지 않는다. 쓰기 중 어느 쪽이든 기한을 넘기면 차단한다. 이전 단일 시각
통신은 종전대로 100ms 미만이다. [현장 연결 순서](../../classroom_prep/real_field/README.md#direct-f75)

기체 전용 `--supervised-onboard-f75`에서는 Nav2 상태 요청 시각도 별도로 전달한다. 해당 요청이 100ms에 도달하거나 응답이 비활성이면 새 양륜이나 스캔으로 대신할 수 없다. 이전의 두 시각만 전달하는 패킷은 기체 내부 모드에서 거부한다. 각 구간 종료 시 확실히 끝난 Nav2 클라이언트는 해제하고, 취소 응답이나 결과가 불확실한 목표는 다음 구간의 출발 근거로 쓰지 않는다.

## 구동부 연결 시험 [초안-팀합의필요]

기존 1초 제한은 한 번 승인한 속도 한 개에 적용된다. 아래 시험에서는 목표 한 건에만 유효한 최초 거리·시간 한도를 주고, 새 명령이 들어올 때도 한도와 누적량을 유지한다. 명령 자체의 200ms 수명과 이전 쓰기 응답 검사는 유지된다. 기본 브링업과 v5 설치본은 변경하지 않았다.

- `OpenCRFrame`은 별도 시험용 Waffle Pi 2.3.7 드라이버와 같은 레지스터를 읽는다. 단일 읽기 스레드에서 `read_data_set()` 직후 읽기 시작 시각과 원래 메시지 시각을 기록한다. 통신 실패, 읽는 동안 보드 시각 변화, 오류·버튼·교정 중·토크 꺼짐·전압 이상은 거부한다. `match`에 같은 시각의 양륜·보정 IMU·오도메트리를 넣는다. 센서 출처와 정지 수단, 통행 여유 등 독립 조건은 자동으로 참이 되지 않는다.
- [FeedbackJoin](feedback_join.hpp)은 목표별로 고정한 센서 GID 4개와 원본 보드 읽기를 대조하는 기체 안의 수신부다. 단일 실행 흐름에서 `capture` 후 `raw`, `joints`, `corrected`, `odometry`로 실제 발행자와 메시지를 전달한다. 서로 다른 토픽끼리는 순서가 바뀌어도 된다. 각 토픽은 가장 오래된 미수신 시각과 정확히 일치해야 한다. 외부에서 확인한 단일 발행자와 그래프 GID를 `Input`에 넣고 `take(기체_단조시각_ns, input)`이 참인 경우에만 새 관측으로 쓴다. 거짓이면 대기 중이므로 이전 표본을 재사용하지 않는다. 누락·중복·출처 변경·180ms 만료·원본과 보정 IMU의 불일치 등으로 예외가 나면 감시자도 즉시 `invalidate()`한다. 메모리 시험에서 처음부터 철회한 목표에 0 응답과 이후 새 정지 표본 4개가 모일 때만 정지를 확인했다.
- `LegWorker(device, binding, plan, initial)`의 장치는 해당 감시자만 속도를 쓰는 `write_guarded` 계약을 제공해야 한다. 첫 완전한 관측이 순번 1이다. 후속 관측은 `submit(sequence, input)`으로 전달한다. 이전 쓰기가 완료되지 않은 상태에서 다음 입력을 넣거나 순번을 건너뛰면 잠근다. 상태 확인 `receipt()`는 처리 중에는 빈 값이고, 처리 후 순번·초기 계획·양륜 정지 근거를 반환한다. `healthy()`는 SDK 잠금 안에서도 대기하지 않는다.
- 감시 스레드는 입력이 없을 때 약 5ms마다 이전 명령과 관측, 쓰기의 기한을 확인한다. 기한이 지나면 0 쓰기를 시도하고 오류로 잠근다. 정상 철회는 `revoke()`로 깨운 뒤 새 명령 없이 관측을 계속 넣어 정지 근거를 확인한다. 변환 실패나 통신 장애는 `invalidate()`로 차단한다. 정지 확인 전 감시자를 닫아도 0 전송을 시도하고 오류를 유지한다.
- 실물에서는 C가 실제 SDK와 독립 정지 장치, 현장 승인, 기체에서 대조한 최신 센서와 신호를 연결하고 D와 속도 출력 경로를 확인해야 한다. 기존 속도 발행자나 다른 쓰기 스레드와 함께 사용할 수 없다. 호스트 프로세스 정지나 직렬 통신 자체가 막혔을 때의 제동은 이 시험으로 확인할 수 없다.

실차 연결 전에는 관제 예약 시각과 Nav2 실행 시작 시각을 분리해야 한다. 현재 가상 장치가 주입하는 사전 0 명령과 승인, 승인 직후의 새 0은 실차에서 독립적으로 확인해야 한다. 기존 `stage_driver.py`는 단발용 `DriverGuard`만 생성한다. 이 수신부와 `LegWorker`를 기본 브링업에 연결하거나 기존 감시자와 동시에 실행하지 않았다.

저장소 루트에서 다른 시뮬레이터를 끈 상태로 실행한다. 전용 소켓과 새 가상 직렬 포트만 만들며 실제 포트를 지정할 수 없다.

```bash
source /opt/ros/jazzy/setup.bash
MOVEIT_TEST_GUARD_PTY=1 python3 -m pytest -q experiments/command_watchdog/continuous/test_leg_worker.py
python3 -m pytest -q experiments/classroom_prep/real_field/test_bench_watchdog.py
```

1. **메모리 시험 5건**. [leg_bench.cpp](leg_bench.cpp)의 `--leg 목표UUID 상태GID 계획UUID 지도버전 최초경로m`는 합성 입력 전용이다. 한 줄에 `tick 잔여거리m 전진m/s 회전rad/s` 또는 `revoke`를 쓰면 합성 시각이 50ms씩 진행하고 JSON 한 줄을 반환한다. 최초 이동 직전에만 합성 승인과 새 0을 별도 시각에 주입한다. 승인과 피드백을 만드는 부분은 이 시험 프로그램에만 있다. 1.2m를 40초간 적분하고 정지 후 재입력, 한도 초과, 안쪽 바퀴 정체, 정지 확인 전 입력 종료를 검사했다. 호스트의 실제 시간 경과는 평가하지 않는다.
2. **가상 포트 시험 12건**. [leg_worker_test.cpp](leg_worker_test.cpp)는 상위 프로세스의 [MockOpenCR](../mock_opencr.py)과 통신한다. Python이 24바이트 속도 쓰기 및 레지스터 읽기를 모의 보드에 전달한다. 실제 SDK와 모터는 사용하지 않는다. 호스트 시계로 1초를 넘겨 곡선 속도를 56회 갱신하고, 철회 직후 새 입력 없이 0을 쓴 뒤 새 양륜 정지 4개를 확인했다. 순번 누락, 이전 쓰기 중 추가 입력, 토크 상태 이상, 입력 중단, 조기 종료, 0 응답 유실, 정지 확인 뒤 재입력, 만료된 첫 읽기, 선택 전 철회, 보드 표본 누락·재사용에서는 0과 잠금을 확인했다.

[관제 연결용 가상 장치](../../classroom_prep/real_field/bench_watchdog.py)에서는 철회 즉시 C++에 `revoke`를 전송한다. 다음 관제 주기가 없어도 0 쓰기는 진행된다. 첫 `stopped()`에서 그 응답을 한 번만 소비한다. 쓰기부터 한 줄의 응답을 모두 받을 때까지 호스트 단조 시계로 150ms를 넘기면 실패한다. 합성 시계가 멈추거나 응답 일부만 도착해도 이 기한은 연장되지 않는다. 승인·정지 판정의 근거는 여전히 모의 데이터다.

### 실차 관제 연동에 남은 계약 [초안-팀합의필요]

[PlannedDriver](../../classroom_prep/real_field/planned_driver.py)와 기체의 `LegWorker` 사이에 [LocalWatchdog](../../classroom_prep/real_field/local_watchdog.py)와 [serve_leg](local_link.hpp)를 추가했다. 같은 Linux 호스트에서 상위 프로그램이 넘겨준 전용 AF_UNIX SOCK_SEQPACKET 소켓 쌍만 사용한다. `field_runtime.local_control_session`은 한 목표용이다. 종료 뒤 복귀하려면 새 예약과 별도 연결이 필요하다. 소켓 경로 공개, 자동 승인, TCP 전달은 지원하지 않는다.

C++ 측은 독립적으로 확인한 바인딩과 계획, SDK 및 관측 콜백이 필요하다. 관제 요청은 속도와 승인을 제공하지 않는다. 각 응답 대기는 최대 75ms로 제한한다. 시험용 콜백은 가상 포트 전용이다. [정지 검사](stationary_link.cpp)는 inspect 요청만 처리해 120회 읽고 종료한다. 정지 검사 결과로 제동을 증명할 수 없다. 실차 입력 콜백·감독 프로세스·장치 독립 정지 검증은 미완료이며 기본 브링업에는 연결하지 않는다.

| 관제 | 기체와 대조할 값 |
|---|---|
| `bind` | 목표 UUID, 상태 발행자 GID 전체, 계획 UUID, 지도 버전, 최초 경로 길이, 계산한 거리·시간 한도를 고정한다. 실차의 승인과 센서 확인은 별도다. |
| `exchange` | 첫 순번 1부터 `Heartbeat.seq`와 `Receipt.sequence`를 일치시킨다. 순번마다 새 보드 표본이 필요하다. `issued`는 관측값이며 기체 속도 명령을 대신할 수 없다. |
| `revoke`와 `stopped` | 철회만으로 시도한 0 쓰기는 입력 순번과 보드 읽기를 갱신하지 않는다. 다음 `stopped` 순번에는 명령·승인 없이 새로 결합한 표본을 `submit`하고 그 응답을 사용한다. |
| `Feedback`과 `release` | `StopReport`의 `zero_ack_at`, `last_read_at`, `checked_at`을 각각 `zero_ack_ns`, `read_ns`, `checked_ns`로 전달한다. `pending`은 대기, `fault`는 잠금이다. `confirmed`도 양륜 근거만 뜻한다. 해제 전에는 새 응답과 목표 종료·미송신·정지 근거를 다시 대조한다. |

`Heartbeat.stamp`와 `Feedback.stamp`는 관제 프로세스의 단조 시계 초 단위다. 보드 읽기 시작·쓰기 완료·0 응답과 `PlanSample.stamp`는 기체 단조 시계 ns 단위다. ROS 헤더는 원본 시스템 시각을 유지한다. 장비 간 단조 시계를 직접 빼거나 수신 시각으로 원본 수명을 늘리지 않는다. 전달 지연의 상한과 시계 오차를 확인할 수 없으면 잠근다.

철회 이후에는 0 쓰기 응답이 와도 장치 생존 신호를 다시 보내지 않는다. SDK가 속도 바이트를 이미 선택한 다음 철회되거나 기한이 지나면 진행 중인 1회 쓰기는 직렬 포트에 도달할 수 있다. 응답 시 이를 감지하면 즉시 0을 다시 시도하고 잠근다. 그 0 쓰기는 정상 정지 근거로 쓰지 않는다. 통신 자체가 막힌 경우의 정지는 기체의 독립 정지 장치로 확인해야 한다.

### 감속 끝단과 속도 단위 대조 [초안-팀합의필요]

[실차 설정 초안](../../../ros2_ws/src/amr_navigation/config/nav2_real_overrides.yaml)의 20Hz, 감속 0.50m/s²·1.00rad/s²를 예로 들면 (0.03, −0.10)에서 정지를 요청할 때 (0.005, −0.05)를 거쳐 (0, 0)에 이를 수 있다. 첫 감속값의 전진 성분은 OpenCR 0.01 단위보다 작고 두 출력의 원본 시각은 같을 수 있다. 양의 최소 속도로 올리거나 새 시각을 붙이면 안 된다. 작은 성분 하나만 잘라내도 회전 경로가 달라진다.

[호환성 검사](smoother_compat.py)의 `assess_tail`은 비교용 함수다. 원래 목표와 상하위 발행자가 맞고, 상위 정지 요청과 동일한 시각을 유지한 채 방향 반전 없이 줄어든 명령만 철회로 분류한다. 실제 연결 시 상위 정지가 확인되는 즉시 `revoke()`를 호출하고 감속 꼬리를 추가 구동에 쓰지 않는다. 근거가 없거나 시각 역행·재가속·일반 주행 중 단위 미만 입력은 `invalidate()` 대상이다. 양쪽 모두 0을 요구하고, 정상 해제에는 별도 정지 근거가 필요하다. 이 분류기는 주행 승인·제동 확인·명령 변환을 하지 않으며 드라이버에 배포하지 않았다.

저장소 루트에서 D의 [기록 형식](../../../ros2_ws/src/amr_navigation/amr_navigation/sim_trace.py)에 맞는 파일을 읽는다. 원본 경로, 위치, 개별 메시지, 발행자 식별자는 출력하지 않는다.

```bash
python3 -m pytest -q experiments/command_watchdog/continuous/test_smoother_compat.py
python3 -m experiments.command_watchdog.continuous.smoother_compat "$NORMAL" "$ROUND_TRIP" "$INTERRUPT"
```

기존 Gazebo 일반 도착·왕복·취소 세 기록에서 명령 848개 중 실차 속도 범위 밖 830개, 범위 안에서 단위 미만 성분이 있는 명령 3개를 확인했다. 시각 역행은 0개, 같은 시각 반복은 17개였고 그중 16개는 크기가 줄었다. 속도와 시각은 중복 집계한다. 모든 행의 발행자 GID가 비어 있고 상위 정지 명령·목표 UUID·수신 벽시계가 없어 정상 감속으로 확정할 수 없다. SIM 속도를 실차 값으로 축소하지 않았다.

## 입력 계약

- 목표 시도마다 별도 `Session(Binding)`을 생성한다. 16바이트 목표 UUID, 속도 발행자, 원본 IMU·양륜·보정 IMU·오도메트리·스캔 발행자의 전체 GID를 고정한다. GID는 16바이트 또는 24바이트다.
- [목표 서버](../../classroom_prep/real_field/README.md)의 `bind(goal_id, status_gid)`에서 32자리 16진수 목표 ID를 16바이트로 복원하고 상태 발행자 GID도 보관한다. `GoalEvidence`는 이 둘을 최신 Nav2 상태 목록과 실제 수신 발행자에 대조한다. 실행 중인 단일 목표만 허용하고, 목표 수락 시각 이전 또는 같은 시각의 속도를 거부한다. 상태 목록은 주기적인 생존 신호가 아니다. TwistStamped에 목표 UUID가 없으므로 별도로 제어기부터 최종 속도 발행자까지 단일 경로와 취소 후 잔여 명령 부재를 확인해야 한다.
- 독립 감시자가 직전 출력의 실제 쓰기 응답과 현재 상태를 확인하고 100ms 미만 간격으로 직렬화해 `step(Time, Input)`을 호출한다. 명령이 끊긴 동안에도 검사한다. `sequence()`는 첫 호출 전 0이며 직전 판단의 순번을 반환한다. 이 번호를 확인 없이 응답으로 복사해서는 안 된다. 종료·취소·승인 철회 또는 결과 유실 시 `active`를 거짓으로 한다.
- 매 주기 동작 중인 감시기와 정지 수단, 구역 통제, 위치 추정, 통행 여유, 단일 발행자와 센서별 출처, 보드·토크·버튼·전압·센서 유효성 근거가 필요하다. 모든 허용 플래그의 기본값은 거짓이다. 외부 검증기는 메시지 원본의 프레임, 공분산과 수치, 시간, 출처를 확인해야 한다. 정지 상태의 기록 재생으로 이 플래그를 채우지 않는다.
- 새 표본은 한 번만 넣는다. 보드 시각은 ms이고 나머지 시각은 ns다. 양륜과 같은 시각의 IMU·오도메트리가 필요하다. 기존 180ms 보드와 500ms 스캔 만료, 원본 30cm 이내 근접점 정지, 11.20V 하한을 유지한다. 기둥 후보도 근접점에 포함한다. 동작 중 500ms 내에 바퀴 속도와 엔코더 변화가 모두 관측돼야 한다.
- 예약 시점의 상태 발행자 GID를 `Binding.navigator`에 고정한다. 이후 실제 상태 발행자가 달라지면 속도 발행자가 그대로여도 해당 시도를 종료한다.
- 양륜은 각자 명령 방향과 일치하는 속도와 같은 방향의 2틱 초과 변위를 보여야 한다. 한쪽 바퀴만 돌거나 정지 중 1틱씩 흔들려도 다른 쪽의 정지 판정을 갱신하지 않는다. 드라이버의 `waffle_pi.yaml` 바퀴 간격 0.287m와 `joint_state.hpp`의 `RPM_TO_MS` 환산값을 사용하는 시험용 판정이다. 안쪽 바퀴가 거의 정지하는 급회전은 잠길 수 있다. 바퀴 미끄러짐이나 절대 주행 거리를 판별하지 않는다.
- 출발하려면 0 쓰기 확인 후 새 정지 표본 4개와 0 명령 3개, 현장의 별도 일회 승인, 이후 작성된 새 0 명령 순서가 필요하다. 승인 후 750ms 안에 시작해야 한다. 이동 중 0 명령과 모든 오류는 세션을 종료하고 이후 항상 0을 반환한다. 재시작 후 미완료 목표 잠금과 재사용 금지는 호출 측에서 유지해야 한다.
- 명령의 시각은 증가해야 하고 수신 당시 150ms 미만이어야 한다. 200ms 유효 시간에서 운송 지연을 뺀다. 전진 최대 0.03m/s, 회전 최대 0.10rad/s이고 각 축의 0이 아닌 최소 크기는 0.01이다. 매 주기 반환값은 기존 정수 단위로 절삭한다.
- **기본 시험 설계값**은 0.85m 한 구간에 대해 승인 후 105초, 누적 이동 0.90m, 누적 회전 6.65rad다. 방향 전환 두 번과 직진을 가정한 한도다. 명령 적분과 오도메트리 누적치 중 큰 값으로 검사하고 다음 감시 주기를 예약한다. 속도나 곡률을 바꿔도 한도는 갱신되지 않는다. 실차 제동 거리나 안전 보증 수치로 사용하지 않는다.

## 종료 후 양륜 확인

감시자는 속도 명령 수신과 별도로 `DriverCycle::poll`을 호출한다. 판단 주기와 연속 쓰기 응답 사이 간격은 각각 100ms 미만이어야 한다. 예를 들어 직전 응답부터 49ms 후에 쓰기를 시작해 51ms 만에 완료하면 응답 간격이 100ms여서 잠근다. 쓰기 중 시계 차이와 센서·속도 만료도 재확인한다.

철회 후 첫 0 쓰기나 새 명령의 응답이 올 때까지 직전 주행 명령의 기한을 유지한다. 응답 시 원본 시각과 수신 지연을 반영한 단조 시계 중 하나라도 200ms에 도달하거나 한쪽 바퀴의 움직임이 500ms 동안 확인되지 않으면 `fault`로 잠근다. 이후 정지 표본으로 이 오류를 해제할 수 없다.

1. 외부 취소는 `revoke()`로 예약을 철회한다. 이동 중 첫 0 명령도 해당 시도를 끝낸다. `poll`이 거짓을 반환한 뒤에도 0 쓰기와 관측을 계속한다. 철회 뒤 `active`는 거짓이어도 되며 나머지 출처·인터록·센서 검사는 유지한다. 새 속도 명령(0 포함)이나 승인이 오면 잠근다.
2. 종료 후 첫 0 쓰기 응답보다 늦게 읽기 시작한 새 표본만 정지 근거로 센다. 원본 시각도 응답 이후여야 한다. 양륜 속도 0이 4회 연속이고 구간 전체에서 각 엔코더의 범위가 2틱 이하여야 한다. 정지 확인 전 움직임은 횟수를 초기화하고 확인 후 움직임은 오류로 잠근다. 정지 중에도 누적 이동·회전 한도를 검사한다.
3. 감시자 스레드에서 `stop_report(Time now)`로 `pending`(근거 부족), `confirmed`(양륜 정지 확인), `fault`(오류 또는 만료)를 읽는다. 보고서에는 목표 UUID와 Nav2 상태 발행자 GID, 첫 0 응답·최근 보드 읽기 시작·최근 쓰기 완료 시각이 있다. 시각은 기체 내부 단조 시계 ns다. PC 시계와 직접 비교하지 않는다. 판단 이후 100ms, 보드 180ms, 스캔 500ms 중 한 기한이라도 만료되면 확인을 거부한다.
4. `confirmed`는 양륜 관측 결과다. A가 같은 목표의 종료, 하위 목표 부재, 속도 송신 종료와 위치를 별도로 확인해야 한다. 다른 목표나 새 세션에서 이 근거를 재사용하지 않는다. 실행 중이던 프로세스·통신·물리 장치가 멈췄을 때의 제동 성능은 미확인이다.

## 메모리 시험

Jazzy 환경의 이 디렉터리에서 Bash로 실행한다.

```bash
set -e
work=$(mktemp -d)
for part in session driver_cycle ros_input route_budget; do
  g++ -std=c++17 -Wall -Wextra -Werror -pedantic -fsanitize=undefined -fno-sanitize-recover=all \
    -I/opt/ros/jazzy/include/{action_msgs,unique_identifier_msgs,geometry_msgs,nav_msgs,sensor_msgs,std_msgs,builtin_interfaces,rmw,rcutils,rosidl_runtime_cpp,rosidl_runtime_c,rosidl_typesupport_interface} \
    "${part}_test.cpp" -o "$work/$part"
  "$work/$part"
done
```

A의 BENCH에서 같은 목표와 상태 발행자에 대한 정지 결과를 대조하려면 위에서 빌드한 시험 프로그램을 사용한다. 아래 두 인수는 소문자 16진수로 쓴 합성 목표 UUID(16바이트)와 상태 발행자 GID(16 또는 24바이트)다. 출력은 합성 시계로 만든 시험용 JSON 한 줄이며 REAL 입력으로 사용할 수 없다.

```bash
"$work/driver_cycle" --stop-report 00112233445566778899aabbccddeeff ffeeddccbbaa99887766554433221100
```

**안쪽 바퀴가 느린 급회전** — 바퀴 간격 0.287m와 속도 레지스터 최근접 정수 반올림을 가정한 합성 시험에서, 전진 0.01m/s와 각속도 ±0.07rad/s의 조합은 안쪽 바퀴 속도의 절댓값이 0.000045m/s라 레지스터가 0이었다. 양방향 모두 500ms에 정지했다. 같은 조건에서 ±0.06과 ±0.08rad/s는 500ms까지 동작이 유지됐다. 실제 펌웨어의 변환과 바퀴 동작은 C·D가 확인해야 한다. 한쪽 바퀴가 멈췄을 때의 차단 기준은 유지했다.

## 목표에 묶인 거리·시간 한도 시험

[leg_budget.hpp](leg_budget.hpp)의 `LegPlan`을 별도 인수로 넘긴 `Session(binding, plan)`과 `DriverCycle(binding, plan)`에서만 장거리 후보를 평가한다. 기본 생성 방식은 0.90m·105초, 현장 v5는 1초 제한을 유지한다. 실제 포트와 브링업에 연결하지 않는다.

1. [관제 BENCH](../../classroom_prep/real_field/budget_bench.py)의 목표·계획 ID는 0이 아닌 16바이트 UUID로 복원하고 지도 리비전은 영문·숫자·하이픈·밑줄 1~128자로 고정한다. `LegPlan.planned_m`은 첫 경로 길이의 반올림 전 m 값이다. 0.16m 초과 5m 이하만 받는다. 첫 `PlanSample.remaining_m`은 이 값과 같아야 한다. 별도 수동 승인도 해당 계획 ID를 포함해야 한다.
2. 감시 주기마다 같은 목표·계획 ID와 리비전의 `Input.plan`을 넣는다. 관측 시각은 기체 단조 시계 ns이며 180ms 미만, 매번 증가해야 한다. 새 표본으로 이미 만료된 직전 표본을 덮을 수 없다. 이전 명령이 남을 수 있는 쓰기 응답까지 검사한다. PC 시각을 복사하거나 낡은 경로의 시각만 갱신하면 안 된다.
3. 외부 검증기가 현재 위치부터 남은 경로를 계산해 매번 0~5m 값을 전달해야 한다. 같은 목표 안의 우회는 최초 예산으로 감당할 수 있어야 한다. 누적 거리와 남은 경로에 3mm를 더한 값, 누적 회전량에 0.01rad를 더한 값, 첫 표본 접수 후 경과 시간과 남은 거리/0.03에 0.1초를 더한 값 중 하나라도 각 상한에 닿으면 0을 반환하고 잠근다. 누적량은 명령 적분과 오도메트리 중 큰 값이다. 오류 후에는 별도 신규 시도와 재승인이 필요하다.
4. 장거리 시험에서 4.5m 합성 입력을 150초 동안 처리했다. 계획 교체·유실·만료, 거리 초과 우회, 시간 부족, 회전 한도, 쓰기 중 만료도 검사했다. 이 시험은 메모리로 명령과 응답을 주고받는다. 실제 경로 잔량 검증·관제 전송·양쪽 시계 근거·재시작 후 ID 재사용 방지·장치 적용과 제동 여유는 현장 검증 전이다.

### 예산 계산 대조

[route_budget_test.cpp](route_budget_test.cpp)는 합성 경로 5구간(합계 11.60m)을 각기 다른 목표로 계산한다. 위에서 빌드한 `"$work/route_budget"`에 계획 경로 길이(m) 다섯 개를 순서대로 전달하면 로컬 비교도 가능하다. 입력·결과는 비공개로 유지한다. 구간당 0.16m 초과 5m 이하의 유한값만 분석한다. 상한은 이 예제에서 비교할 범위다.

- 구간 시작 시 계획 길이의 110%와 0.90m 중 큰 값을 고정한다. 우회량이 5cm를 넘은 SIM 사례를 고려한 비교 가설이며 주행 도중 늘리지 않는다. 0.90m 초과분을 0.03m/s로 나눈 뒤 초 단위로 올림해 기존 105초에 더한다. 최대 속도로 직진하는 단순 추정이며 지연·회전·감속이 있는 실차 소요 시간은 미확인이다.
- 50ms 간격 합성 입력으로 `Session`과 같은 명령 적분·오도메트리 누적 거리 중 큰 값에 다음 100ms 이동분을 예약한다. 방향을 바꾸는 우회 초과, 고정 오도메트리, 중단과 목표 교체, 과도한 거리 거절을 검사한다.
- `"$work/route_budget" --estimate 4.5`는 `Session`과 같은 산식으로 예산 JSON을 출력한다. 6.65rad 회전 제한은 두 시도 방식 모두 유지한다. 경로를 임의 분할하거나 정지·재승인을 생략하지 않는다. 이 시험은 Nav2나 드라이버를 실행하지 않으며 통과 결과는 현장 허용값으로 사용할 수 없다.

합성 시각 및 응답을 사용한다. 실제 목표 도착, 무선·직렬 장애 시 제동, 감시 프로세스 정지, 기구 여유는 실물 검증 전이다.

### 구간 감시기와 SDK를 한 쓰기 경로로 검증

기본 socketpair 시험에 더해, 별도 빌드의 Jazzy SDK 래퍼가 MockOpenCR의
새 PTY만 읽고 쓰는 경로를 검사한다. `LegWorker → DriverCycle → write_guarded`
하나만 사용한다. 같은 장치에 C의 별도 OpenCrBridge 작업자를 같이 띄우지 않는다.
실차 드라이버의 쓰기 권한 전환이나 장치 독립 제동을 검증하는 시험은 아니다.

Jazzy 환경에서 저장소 루트를 기준으로 `TB3_SOURCE`는 해시 검사를 통과하는
turtlebot3_node 소스 폴더, `DXL_CPP`는 linux64 라이브러리를 빌드한
DynamixelSDK의 c++ 폴더로 지정한다. 원본 드라이버는 수정하지 않는다.

```bash
MOVEIT_TEST_SDK_LEG=1 python3 -m pytest -q \
  experiments/command_watchdog/continuous/test_leg_worker.py -k single_writer
```

정상 조건은 비영 명령 56회, 1초 초과 갱신, 철회 후 0 응답과 새 양륜 정지
표본 4개를 확인한다. 나머지 8개는 순번 건너뜀, 표본 누락·재사용, 정지 후
재입력, 만료된 첫 표본, 입력 단절, 종료와 정지 응답 유실이다. 정상 동작의
시간 초과는 실패로 보존한다. ROS 센서와 진행량은 합성 입력이다.

간헐적 응답 누락을 조사할 때는 같은 시험 환경에서 아래처럼 별도 프로세스로
호스트 지연을 대조할 수 있다. 5ms마다 깨어나 15ms 초과 간격 또는 2ms 초과
시계 편차를 기록한다. 시험 실패 구간과 겹친 시각을 표시하며 pytest의 실패
코드는 유지한다. 겹친 시간만으로 SDK 오류나 기체의 고장 원인을 단정하지 않는다.

```bash
MOVEIT_TEST_SDK_LEG=1 python3 -m experiments.command_watchdog.continuous.pty_timing \
  -q experiments/command_watchdog/continuous/test_leg_worker.py -k single_writer
```

### 기체의 Jazzy SDK와 UTM 비교

기존 시험용 원본은 `TB3_SOURCE`로 지정한다. 설치된 Jazzy의 `libdynamixel_sdk.so`를 사용하려면 아래처럼 실행한다. 소스 빌드를 쓰는 UTM에서는 `MOVEIT_TEST_JAZZY_SDK`를 해제하고 기존처럼 `DXL_CPP`를 지정한다. 두 경우 모두 테스트가 생성한 가상 포트만 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
MOVEIT_TEST_SDK_LEG=1 MOVEIT_TEST_GUARD_PTY=1 MOVEIT_TEST_JAZZY_SDK=1 \
python3 -m experiments.command_watchdog.continuous.pty_timing -q \
    experiments/command_watchdog/continuous/test_leg_worker.py
```

시간 민감 시험은 같은 VM에서 먼저 단독으로 측정하고 병행 부하는 별도 결과로 보관한다. 실패 시 요청·응답 크기, 회차, 가장 최근 읽기와 쓰기 확인 이후의 시간, 독립 프로세스의 관측 공백을 확인한다. `reason`은 `session.hpp`의 Reason 순번이다. SDK 응답 없음과 VM 전체 실행 지연은 함께 일어날 수 있다. 병행 실패를 성공으로 바꾸거나 자동으로 구동 권한을 되살리지 않는다.

### 12월 28일 · 직접 Nav2 입력 준비와 75cm 가상 포트 시험

[NavFrame](nav_frame.hpp)은 한 목표에 고정된 발행자, 실행 중 UUID, 원본 시각, 속도, 스캔과 같은 보드 읽기에서 나온 네 센서 메시지를 검사한다. 새 입력이 이전 입력을 덮어쓰거나 정지 이후 명령이 오면 해당 수신기를 폐기한다. 호출자는 변환 예외 발생 즉시 작업자를 무효화해야 한다. 현재 연결 대상은 가상 포트 시험이다. 실차에서 쓸 구독자·승인·정지 감독 프로세스를 대신하지 않는다.

기존 SDK 가상 포트 환경에서 아래 옵션으로 장기 시험을 실행한다.

```bash
MOVEIT_TEST_GUARD_PTY=1 MOVEIT_TEST_SDK_LEG=1 MOVEIT_TEST_TWO_LEGS=1 \
  python3 -m pytest -q experiments/command_watchdog/continuous/test_leg_worker.py
```

전진 75cm와 복귀에 서로 다른 목표 ID와 새 가상 포트를 사용한다. 복귀 시작은 명목상 도착점이다. 복귀 시 제자리 반 바퀴, 직진, 원래 방향 정렬 순으로 가상 엔코더를 적분한다. 각 구간의 0 응답 이후 정지 표본을 검사한다. 바퀴당 모의 단위는 8 tick/s, 바퀴 반경 33mm, 윤거 287mm를 사용한다. 이 옵션은 PTY에서만 사용한다. 실제 Nav2 경로 추종, 마찰, 제동 거리, 기체의 물리적 복귀 오차는 측정하지 않는다.

#### 실패 시각을 #68과 비교하는 방법

저장소 루트에서 위 SDK 환경을 준비하고 외부 장치 없이 실행한다. 시간 초과를 통과로 재분류하지 않는다.

```bash
MOVEIT_TEST_GUARD_PTY=1 MOVEIT_TEST_SDK_LEG=1 MOVEIT_TEST_TWO_LEGS=1 \
  python3 -m experiments.command_watchdog.continuous.pty_timing \
  -q --tb=short experiments/command_watchdog/continuous/test_leg_worker.py \
  -k 'two_pty_legs or host_kill'
```

- 시험의 20ms는 읽기 시작부터 다음 읽기 시작까지의 목표 주기다. 매번 직전 실제 시작에 맞추므로 지각분을 보충하는 연속 쓰기가 없다. 새 양륜 읽기가 두 비영 쓰기 사이에 없으면 실패한다.
- `cycle_fail`의 `wake_age_us`는 직전 읽기 시작부터 다음 주기 기상까지, `ack_age_us`는 직전 성공 보고에 반영된 쓰기 응답부터 예외 처리까지다. 보고 조회·오류 출력 시간도 들어갈 수 있어 SDK 호출 시간과 구분한다.
- `write`는 실패 직전 최대 네 건의 호출 순번이다. 정지용 0 쓰기도 포함되어 상위 입력 순번과 다를 수 있다. 한 행 안에서 시작 → 잠금 후 선택 진입 → 판정 종료 → SDK 반환의 단조 시각(ns)을 비교한다. `ok=1`도 기한 내 수신이나 실제 제동을 보증하지 않는다.
- 실행기는 타이머 공백이 없는 통과 건도 출력한다. 실패 시 `cycle_ms`와 `ack_age_ms`를 비교하고, 같은 주기 안에 시작과 반환이 모두 기록된 쓰기만 `writes_in_cycle`에 집계한다. `max_decision_to_return_ms`는 이 중 판정 종료부터 반환까지 가장 긴 시간이다. 정지 쓰기와 스케줄링 대기도 포함할 수 있고 주기 경계에 걸친 쓰기는 빠지므로 통신 왕복 시간으로 해석하지 않는다. 완전한 행이 없으면 `unknown`이다.
- `probe_overlap_ms`는 직전 성공 표본부터 실패 처리 시각까지의 구간을 우선한다. 해당 기록이 없을 때만 읽기 또는 보고 오류 구간을 사용한다. 타이머 중첩만으로 원인을 확정하지 않는다.
- `test_virtual_out_and_back_75cm`은 별도 50ms 고정 시계로 직진·반회전·정지를 검증한다. 실제 시계와 PTY로 측정한 시험과 별도로 집계한다.

[scan_audit](scan_audit.cpp)는 동일한 원본 스캔 변환기로 근접점과 최대 시각 간격을 집계한다. 신뢰하는 동일 세션의 Jazzy LaserScan CDR 앞에 각 메시지의 바이트 수를 little-endian uint32로 붙여 표준 입력으로 전달한다. 여러 기록을 시각 역순으로 이어 붙이지 않는다. 종료 코드 0은 해석 성공만 뜻하며 출력의 motion_authorized는 항상 false다. [재생 시험](test_scan_audit.py)에 빌드와 입력 예시가 있다.

## #69 보정 IMU와 Nav2 승인 연결 재현 (BENCH 전용)

[시험](live/test_nav_pty.py)은 실제 Jazzy bt_navigator를 격리된 네임스페이스에 띄운다. 계획 요청과 이동 요청에서 서로 다른 UUID를 받아 [가상 보드 실행 파일](live/nav_pty.cpp)에 전달한다. 계획 서버는 고정 경로를 반환하며 FollowPath 서버는 요청만 기록한다. 실제 주행 제어기와 연결하지 않는다.

1. 같은 SDK 읽기에서 원본 IMU와 양륜 상태를 발행한다. 정지 상태에서 2초 이상 작은 방향 오차를 누적시켜 ExactPairs의 보정량이 실제로 바뀌는지 확인한다. 같은 시각의 보정 IMU와 바퀴를 받은 TurtleBot3 Odometry의 방향을 보정 결과와 비교한다.
2. Nav2 실행 중인 목표와 상태 발행자 GID를 확인한다. 별도 로컬 소켓에서 목표·계획 UUID와 단조 시각이 맞는 승인을 한 번만 받는다. 시험의 승인과 무관하게 68번째 주기부터 합성 속도를 넣는다.
3. 정상 승인 시 가상 바퀴의 이동과 철회 후 정지를 확인한다. 승인 누락·목표 불일치·계획 불일치·만료는 처음부터 속도 0, 주행 중 중복 승인은 마지막 속도 0을 요구한다. 상위 목표와 하위 FollowPath 취소도 확인한다. 의도한 거절 전에 주기가 끊기면 실패로 집계한다.

저장소 루트에서 Jazzy와 시험용 Python 환경을 준비한다. TB3_SOURCE는 stage_driver가 검증하는 TurtleBot3 패키지 원본, DXL_INCLUDE는 dynamixel_sdk 폴더의 상위 경로, DXL_LIBRARY는 해당 SDK 공유 라이브러리 절대 경로다. 실차 실행 환경과 분리해 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
work=$(mktemp -d)
live=experiments/command_watchdog/continuous/live
python3 -m experiments.command_watchdog.stage_driver "$TB3_SOURCE" "$work/node"
cmake -S "$live" -B "$work/build" -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DMOVEIT_DRIVER_INCLUDE="$work/node/include" \
  -DMOVEIT_DXL_INCLUDE="$DXL_INCLUDE" -DMOVEIT_DXL_LIBRARY="$DXL_LIBRARY"
cmake --build "$work/build" --target nav_pty
export PYTHONPATH="$PWD:$PWD/ros2_ws/src/mission_manager:$PWD/web_control:$PYTHONPATH"
export MOVEIT_NAV_PTY="$work/build/nav_pty" WEB_CONTROL_NO_APP=1
python3 -m pytest -q "$live/test_nav_pty.py"
```

가상 직렬 포트와 시험용 속도 토픽만 사용한다. 라이다, 위치 신뢰도, 시야 확보, 보드 정지 보장, 작업자 승인은 시험 입력이다. 이 프로그램을 REAL 실행기로 사용하지 않는다. Gazebo 공항 시험과 관제 BENCH는 각각 별개이며 세 결과를 합쳐 실차 왕복 성공으로 해석하지 않는다.

## #69 단일 장치 실행기 [초안-팀합의필요]

[장치 실행기](live/field_owner.cpp)는 기체에서 OpenCR을 단독으로 열고 같은 읽기에서 IMU·양륜·배터리를 발행한다. 보정 IMU로 오도메트리를 만들고 라이다를 포함해 여섯 토픽을 구독한다. 보정 노드와 LiDAR 드라이버는 별도 프로세스다. 위의 Jazzy SDK 빌드 준비 이후 다음 두 타깃을 구별한다.

| 타깃 | 허용 범위 |
|---|---|
| `field_owner_pty` | 숫자 형태의 가상 직렬 포트만 사용한다. 속도와 목표 상태도 시험 전용 토픽을 쓴다. |
| `field_owner` | 기체 전용이다. `--inspect`와 `--inspect-feed`는 읽기 전용이다. 감독 모드는 같은 호스트의 부모 프로세스가 만든 독립 소켓 두 개 없이는 시작되지 않는다. |

가상 포트 재현은 기체와 분리된 PC에서만 수행한다. Jazzy와 위의 시험용 의존성, PYTHONPATH, 빌드 디렉터리가 필요하다. 비어 있는 로컬 도메인에서만 시험한다.

```bash
cmake --build "$work/build" --target field_owner_pty
ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 \
  MOVEIT_FIELD_OWNER_PTY="$work/build/field_owner_pty" \
  python3 -m pytest -q "$live/test_field_owner.py"
```

### 감독 프로그램과의 연결

1. [device_control_session](../../classroom_prep/real_field/field_runtime.py)에 현장에서 확인한 지도·목표·점유 영역·계획 발행자, 라이다와 보정 IMU의 발행자 ID를 넘긴다. 실행 전 다른 보드 발행자가 있으면 중지한다. 실행 후 새로 나타난 발행자의 이름·타입·ID를 확인한다.
2. 감독 루프는 매 주기 `poll_device()`로 같은 DDS 표본의 발행자 ID·원본 순번·메시지를 읽는다. 보드가 직접 확인하는 원본 IMU 외의 다섯 토픽이 Python으로 전달된다. 양륜·보정 IMU·오도메트리 시각이 일치하면 `step(observation)`으로 독립적인 현장 판정과 대조한다. 목표 발송 전에는 보드에 남은 명령 24바이트와 양륜 속도가 모두 0인지 본다. 이후에는 SDK가 쓰기를 완료한 시각과 정수로 변환한 실제 명령을 쓴다. 이 응답은 바퀴가 움직였다는 증거가 아니다.
3. 웹 접수, 경로 승인, 목표 실행, 모터 승인은 구분한다. [DeviceWatchdog](../../classroom_prep/real_field/device_watchdog.py)는 계획·목표 ID와 유효한 현장 관측을 별도 채널에서 대조한다. 실행 중인 목표가 보일 때까지는 정지 표본만 확인한다. 모터 승인은 현장 감독자의 일회성 `approve_motor` 호출이 필요하며 승인 후 새 정지 명령도 필요하다. 첫 속도가 이미 0이 아니면 실패한다.
4. 철회 즉시 하트비트를 중단한다. `REAL`에서 `confirmed`는 양륜의 정지 근거다. [연결 검사](sdk_leg.hpp)는 정지가 확인된 **다음 읽기부터** 연결 표시(주소 15)가 0이 됐는지 확인한다. 마지막 하트비트 값(주소 19)이 유지되고 양륜 속도와 명령 24바이트가 모두 0이어야 한다. 정지 확인 전 연결 해제와 이후 재연결은 실패다.
5. [종료 처리](local_link.hpp)는 정지 확인 뒤 연결 만료를 관측한 경우에만 `REAL`의 `release`를 허용한다. 연결 표시가 계속 1이면 대기 시간이 지나도 해제 요청을 거절하고 같은 쓰기 작업자가 0을 다시 시도한 뒤 잠근다. 새 예약과 별도 승인 없이 재개할 수 없다. `BENCH`의 기존 해제 조건은 유지한다. 연결 표시만으로 실물 모터의 제동을 입증할 수 없다.

다음 회귀 시험은 Jazzy 메시지 헤더와 메모리 보드, 로컬 소켓만 사용한다. 정지 후 정상 만료, 2초 넘게 연결 표시 고착, 조기 연결 해제, 만료 후 재연결, 만료 전 해제 요청, `BENCH` 해제를 대조한다. 철회 이후 하트비트가 추가되지 않고 오류 시 0 쓰기가 시도되는지도 확인한다.

```bash
MOVEIT_TEST_GUARD_PTY=1 python3 -m pytest -q experiments/command_watchdog/continuous/test_leg_worker.py -k 'lease_release or release_snapshot'
```

### 12월 29일 · 모터 승인과 보드 연결의 순서

- #80에서 처음 정지 응답만으로 보드 하트비트가 한 번 나간 현상을 재현했다. [로컬 승인](approval.hpp)과 [SDK 연결](sdk_leg.hpp)은 일회성 승인이 유효하고 감시 작업자가 그 주기의 0 쓰기를 확인한 다음에만 첫 하트비트를 허용한다. 승인 대기 중 연결 표시, 카운터 변화, 잔류 명령 또는 양륜 움직임을 확인하면 차단한다. 미승인 취소는 보드에 연결한 적이 없어 연결 만료를 증명할 수 없으므로 현장 인계 성공으로 처리하지 않는다.
- [메모리 시험](session_test.cpp)에서 50ms 주기마다 정지 표본이 계속 들어와도 승인 후 첫 비영 명령이 750ms 이상 늦으면 잠긴다. 승인 301ms·701ms 뒤에는 호스트가 명령을 수용했고 751ms에는 거부했다. 대기 시간만으로 보드가 준비됐다고 볼 수 없다.
- [보드 내부 잠금과 결합한 모의시험](../board_interlock/README.md)에서는 호스트 승인이 있어도 보드에서 독립적으로 정지 근거와 새 승인을 받아야 한다. 호스트 승인 신호를 재사용하거나 대기 시간을 늘려 이 조건을 넘기지 않는다. [보드 상태 대조](board_grant.hpp)는 `REAL` 예약 전부터 잠금 표시를 확인한다. 연결 후 0 응답, 별도 보드 승인, 새 0 쓰기 응답과 같은 번호의 준비 표시 순서를 요구한다. 승인과 준비가 반복돼도 최초 관측에서 100ms가 지나면 차단한다. 기존 보드가 이 표시를 제공하지 않으면 감독 모드로 출발할 수 없다. `--inspect` 등 정지 점검은 유지된다. 별도 입력 장치와 실물 펌웨어는 미검증이다.

### 정지 점검과 가상 포트 결과 · 실차 미배포

- 12월 29일 [프로토콜 2](../board_interlock/FIRMWARE_BUILD.md)로 보완했다. 구판 잠금, 차단 입력 부재, 토크 꺼짐은 모두 감독 시작을 차단한다. 토크가 꺼져 있으면 검사도 사유를 출력하고 종료한다. 주행 철회 후 보드 잠금과 정지 표본을 함께 확인할 때까지 호스트 응답은 `pending`이다. 연결 만료 대기 중에도 계속 확인한다.
- `--inspect`의 `lock_reports=K/N`에서 N은 정지 점검 중 읽은 보드 표본 수, K는 그중 [잠금 표시와 일회 번호 0](../board_interlock/wheel_status.hpp)을 함께 확인한 수다. K가 N보다 작으면 미지원 보드 또는 상태 불일치 여부를 확인한다. 감독 모드는 한 번이라도 불일치하면 출발을 차단한다. 모두 일치해도 독립 제동과 출발 승인은 별도로 확인한다.
- 강의실 PC(x86_64, Ubuntu 24.04·Jazzy)에서 보드 잠금 모의시험 143/143, SDK 가상 포트의 `field_owner_pty` 6/6과 `nav_pty` 6/6이 통과했다. [75cm 구간 시험](test_leg_worker.py)은 기존 복귀 구간에 두 번 회전하는 안 3/3, 전진·복귀 구간 끝에 각각 π만큼 회전하는 안 3/3이 통과했다. 분할안은 반환점 좌표 판정 보완 후 1/1 재확인했다.
- 각 구간은 새 모의 보드와 기준 자세에서 시작했다. 실제 구간 간 인계와 현장 독립 제동은 미실시다. 다음 현장 시험 전에는 양륜별 목표·속도·엔코더 응답 및 별도 승인 입력을 보드에 연결하고, 통신과 독립된 차단 수단을 확보해야 한다. 실제 제동 시간·거리와 재접속 후 무승인 재출발 차단도 확인해야 한다.

### 강의실 PC와 기체의 정지 연결

- 기본값은 로컬 전용이다. 두 장비를 대조할 때만 같은 전용 ROS 도메인, Jazzy Fast DDS, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `SKIP_DEFAULT_XML=1`을 사용한다. `ROS_STATIC_PEERS`에는 상대 장비의 사설 IPv4 하나만 둔다. 별도 프로필·탐색 서버·시뮬레이션 시계는 사용하지 않는다. 이 설정은 인증 수단이 아니다.
- 빈 도메인에서 PC의 [peer_nav](../../classroom_prep/real_field/peer_nav.py)를 먼저 시작한다. D의 파라미터로 `collision_monitor`와 `bt_navigator`를 구성하여 비활성 상태로 둔다. `PEER_PINS`는 차례로 최종 속도와 목표 상태의 발행자 ID다. 신뢰하는 별도 연결로 그 회차의 두 ID를 기체에 전달한다. 재기동한 노드에 이전 ID를 재사용하지 않는다.
- 정지 점검에서는 기체의 실제 라이다·보정 IMU와 [inspect_feed](live/inspect_feed.py)의 `inspect(binary, cmd_gid_hex, status_gid_hex)`를 사용한다. 실행기가 두 발행자를 확인한 뒤 OpenCR을 읽고 보정 오도메트리와 같은 시각에 `odom → base_footprint`를 발행한다. 속도·목표·추가 발행자가 나타나면 점검을 중단한다. 기체의 `MATCHED_SENSORS`와 PC의 `SENSOR_PINS`가 모두 일치하는지 확인한다.
- `PEER_RAW_TIME_READY`는 PC가 수신한 표본의 나이가 0 이상 180ms 미만이고, 연속 표본의 발행 시각 차이가 0 초과 180ms 미만인지 확인한다. `PEER_TIME_READY`는 최종 시간 판정이다. 정지 AMCL을 켜면 실제로 전달한 스캔이 있으며 거부·만료·대기 중인 스캔이 없는지도 반영한다. 최종 결과가 없으면 미확인이다.
- `ODOM_TF_MATCH`는 최근 최대 60개 오도메트리 각각과 동일 시각의 원본 변환을 정확히 대조한다. TF 버퍼가 재구성한 값만 성분별 절대 오차 1e-12 이하를 허용한다. `base_to_scan`과 `map_to_base`는 별도 확인값이다. 프로세스의 정상 종료는 시간·위치·주행 승인을 의미하지 않는다.
- PC의 선택 옵션 `--waffle-pi-model`은 설치된 `turtlebot3_description`의 Waffle Pi URDF와 `xacro`, `robot_state_publisher`로 고정 변환을 확인한다. 불필요한 원격 양륜 구독은 분리한다. 출고 기준상의 차체와 라이다 연결만 확인하며, 재조립 후 센서 위치 실측이나 AMCL의 지도 위치를 대신하지 않는다. 이미 다른 TF 발행자가 있는 환경에서 함께 사용하지 않는다.
- 감독 경로에서는 부모가 `device_control_session(..., peer_gids=(cmd_gid, status_gid))`에 각 16바이트 ID를 전달해야 한다. [PeerRoute](live/peer_route.hpp)는 장치를 열기 전에 확인하고 대기 중 매 주기 및 예약 인계 시 다시 확인한다. 주행 중 발행자·센서·목표 감시는 기존 구동기가 맡는다. 정지 점검 프로그램은 승인과 목표를 발행하지 않는다.

**적용 경계** — 감독 모드는 기체 내 신뢰된 부모 프로세스를 전제로 한다. 소켓 확인만으로 부모가 제공한 현장 판단의 진위가 입증되지 않는다. 활성 Nav2 전체 경로, 실제 AMCL 위치와 차체·라이다 변환, 동적 장애물, 기둥 뒤 독립 시야, 주행 중 시계 대조와 제동 결과를 결합한 감독 운전은 미검증이다. 기본 브링업에서 자동 실행하지 않는다. [보드 정지 판정](live/BOARD_STOP.md)을 참고한다.
