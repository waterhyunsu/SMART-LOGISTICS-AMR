# Nav2 연속 명령과 단절 후 잠금 시험

A의 **Gazebo 전용 실험**이다. 공항 SIM의 공개 월드와 Waffle 모델에서 목표 한 건의 수명에 맞춰 곡선 명령을 받아들인다. 실차용 포트, 승인 신호, 주행 모드는 없다. [실차용 시험 드라이버](../command_watchdog/)는 기존의 1초 제한과 단일 직진 또는 회전 정책을 유지한다. 두 코드를 이어서 실행하지 않는다.

## D 검토 재현 · 12월 24일

계측 중에도 기존 전송 경로는 하나다. [D의 기록기](../../ros2_ws/src/amr_navigation/amr_navigation/sim_trace.py)가 같은 구독을 감싼다. 아래 세 가지 공개 공항 시험에는 다섯 지점 순회의 비공개 지도를 사용하지 않는다.

- 초기 통합 실행에서 오도메트리 공백 229ms, HOME 명령 만료, 활성화 뒤 첫 정지 근거 만료, 위치 추정 종료 요청 시간 초과가 각각 있었다. 실패한 실행을 성공에 포함하지 않았다.
- 공개 월드에는 물리 주기 5ms, 목표 실시간 배율 1, 오도메트리 50Hz, IMU 100Hz를 사용한다. 사용하지 않는 깊이 영상 생성은 제외한다. 20Hz 제어·감속, 5Hz 스캔과 모든 만료 한도는 유지한다. 강의실 순회는 기존 10ms·100Hz 오도메트리 설정을 유지한다.
- 위치 추정 관리 서비스에 미리 연결하고, 활성화 뒤 첫 목표 직전에도 정지 표본을 다시 받는다. 각 시험은 내비게이션과 위치 추정 종료 응답을 받은 뒤 ROS 브리지를 닫고 마지막에 전용 Gazebo 서버를 종료한다. SIGTERM 강제 전환, 노드 오류나 비정상 반환은 전체 실패다. D의 과거 공용 PC 종료 오류 원인은 그 환경에서 재확인해야 한다.
- UTM ARM64 Jazzy에서 이 설정으로 D 기록기를 사용한 S1 왕복·취소·단일 도착이 각 1회 정상 종료했다. 왕복의 독립 오차는 S1 5.03cm·0.0244rad, HOME 5.28cm·0.0253rad였다. 취소 시 마지막 전달부터 0까지 158.5ms, 복구 뒤 비영 입력 거절 1건이었다. 단일 도착은 자체 기준으로 9.92cm·0.1536rad였다. 이 단일 결과는 왕복 기준 8cm·0.10rad를 충족하지 않는다.

### 감속 중 헤더 시각이 바뀌는 경우

아래 비교는 별도 프로세스에서 단독으로 실행한다. 로컬 도메인 97과 임의 이름공간, 합성 입력·출력만 쓴다.

```bash
source /opt/ros/jazzy/setup.bash
MOVEIT_TEST_SMOOTHER_STAMP=1 python3 -m pytest -qs experiments/nav2_guard_sim/test_smoother_stamp.py
```

Jazzy velocity_smoother 1.3.14, 20Hz OPEN_LOOP, 시각 덮어쓰기 옵션 false에서 0.5rad/s까지 올린 뒤 0을 한 번만 보냈다. 그 뒤 추가 입력은 두 조건 모두 0건이었다. 타임아웃 0.2초에서는 첫 변경 헤더가 224.62ms 뒤였고, 격리 비교용 0.4초에서는 417.56ms 뒤였다. 제어기에서 새 입력을 보내지 않아도 감속 중 헤더 시각이 바뀔 수 있다. 비교용 타임아웃은 기본 설정에 적용하지 않는다.

공개 시험에서도 헤더가 바뀐 감속 표본이 있었다. D의 엄격한 동일 시각 조건을 통과한 개수와 실제 비영 수신 개수는 다를 수 있다. 원본 상위 입력과 메시지 GID가 빠진 CSV로 새 입력 부재를 확정하지 않는다. 검사기는 `settled=false`를 유지한다. 종료 후 비영 값을 바퀴로 전달하지 않는다.

## 확인하는 경로

```text
NavigateToPose → controller_server (RPP)
    /cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed
    → collision_monitor → /guard_sim/checked  (TwistStamped)
    → guard_trial → /guard_sim/wheels  (Twist) → Gazebo DiffDrive
```

- 설치된 Jazzy 설정을 임시 디렉터리에 복사해 controller, behavior, smoother, collision monitor, docking의 stamped 옵션을 켠다. 도킹 출력도 smoother 입력으로 보낸다. `/cmd_vel`에 발행자나 구독자가 있으면 실패한다. Gazebo 바퀴 입력에서만 헤더를 뗀다.
- 실행 전 단일 목표 서버, 센서와 명령 발행자, 구독 경로, 연속 4회 정지 오도메트리와 별도 월드 정지를 확인한다. 한 behavior 노드가 여러 플러그인의 발행자를 만들 수 있다. 시작 시 발행자 식별자를 고정하고 명령마다 대조한다.
- 전진 0~0.20 m/s, 각속도 절댓값 0.80 rad/s까지 동시에 허용한다. 실제 smoother 설정 상한은 0.16 m/s와 0.60 rad/s다. 이 값은 SIM 전용이다. 후진, 추가 축, 유효하지 않은 수치, 반복·역행하는 구동 시각 및 150 ms 이상 지연된 구동 입력은 거부한다. 원래 발행 시각을 유지한다.
- smoother가 직전과 동일한 원본 시각으로 구동 명령을 다시 보낸 경우 출력과 시간 갱신을 모두 생략하고 `dropped_duplicates`에 센다. 0은 동일한 시각이어도 즉시 정지한다. 역행은 잠근다.
- 갱신 없는 명령은 200 ms 안에 만료되도록 수신 전에 경과한 시간도 차감한다. 단조 시계와 SIM 시계 중 하나라도 만료되면 잠근다. 오도메트리 180 ms, IMU 250 ms, 5 Hz 스캔 500 ms 미수신도 정지 사유다. 스트림이 시뮬레이션 시계보다 앞설 때는 센서 40 ms, 명령 10 ms까지만 허용한다.
- 한 번 움직인 뒤 0을 받거나, 결과가 도착하거나, 25초가 지나거나, 이상이 발생하면 세션을 끝낸다. 통신이 돌아와도 같은 세션은 다시 열리지 않는다. 새 실행마다 Gazebo와 Nav2를 새로 시작한다.
- 정상 시험에서 1초 넘게 바뀌는 곡선 명령과 목표 성공을 요구한다. Gazebo 월드 좌표 기준 최종 목표 오차 한계는 0.20 m, Nav2의 위치 허용값은 0.10 m다. 두 값은 서로 다른 좌표계와 판정 목적을 갖는다.
- `--interrupt`는 주행 중 최소 1.5초가 지난 뒤 최종 명령 입력만 550 ms 무시한다. 마지막 전달에서 0 출력까지 단조 시계 250 ms 이내, 유효한 복귀 명령 거부, 같은 목표의 취소 응답과 CANCELED 결과를 확인한다. 네트워크 자체를 끊지 않는다.
- `NavigateToPose` 결과와 `FollowPath` 목표 ID별 상태를 함께 본다. 재계획으로 교체된 이전 목표는 ABORTED(6)로 끝날 수 있다. 취소 직전에 실행 중인 목표는 모두 CANCELED(5)여야 하며 정상 도착에서는 SUCCEEDED(4)를 요구한다. 활성 목표가 끝까지 남거나 로그에 ERROR가 있으면 실패한다.
- 초기 시험에서 상위 취소 결과가 도착했지만 하위 결과 대기 중 시간 초과가 발생했다. 20 Hz 제어기 한 주기는 50 ms다. 이 SIM의 `bt_navigator.default_cancel_timeout`만 20 ms에서 500 ms로 변경했다. 이는 정지 명령을 보낸 뒤 결과를 기다리는 시간이며 명령 유효 시간과 별개다.
- 두 시험 모두 시뮬레이터의 별도 월드 측정으로 주행 중 2 cm 초과 변위와 정지 후 6회 연속 정지, 새 오도메트리 4회 정지까지 대조한다. 명령 전달과 물리적 정지를 구분한다. 제어기·도킹·경로 실행·충돌 감시 노드의 종료 상태도 확인한다.

## S1 도착 후 별도 HOME 목표

`--round-trip`은 공개 공항 월드 안의 합성 지점을 사용한다. S1까지 직선거리는 약 0.585m다. 출발 자세는 +X 방향, S1 정차 방향은 +Y, HOME은 다시 +X다. S1 도착·하위 목표 종료·월드 정지까지 확인해야 새 HOME 목표를 보낸다. 두 목표의 ID를 구분하고 이미 종료된 하위 목표의 상태가 다시 들어와도 다음 목표의 성공 횟수에 넣지 않는다. 구간 사이에는 새 센서 표본으로 정지를 다시 확인한다. 두 목표 사이에 0이 아닌 명령이 들어오면 다음 구간을 중단한다. 마지막 목표 확인 후 노드를 종료하는 도중 수신한 비영 명령은 전달하지 않고 `shutdown_nonzero_rejected`에 횟수를 기록한다. 이 값이 0이어도 종료 후 추가 송신이 없다는 증거로 쓸 수 없다. 이전 명령의 유효 기간, 목표마다 두 시계에서 검사하는 25초 제한, 속도 상한과 충돌 감시는 그대로다.

왕복 전용 임시 설정은 회전도 진행에 포함하는 `PoseProgressChecker`를 사용한다. 기존 이동 거리 0.5m·시간 10초 기준을 유지하고 0.5rad 회전도 진행으로 센다. RPP의 `stateful`을 켜고 Nav2 정차 허용 오차를 0.04m·0.05rad로 줄였다. 각 구간에서 월드가 측정한 정차 위치와 방향을 별도로 확인한다. 원래의 단일 구간, 명령 중단 시험과 공통 Nav2 설정은 이 설정을 사용하지 않는다.

### 12월 23일 재현 기록

- 기존 단일 목표를 약 1.22m 떨어진 S1으로 사용한 첫 비교에서는 복귀 중 25초를 초과했다. 짧은 구간에서도 S1과 HOME의 방향을 모두 +X로 두면 복귀 도중 진행 정체가 보고됐다. 이 회차는 두 도착 응답 이후 Gazebo도 강제 종료되어 실패로 기록했다.
- 회전을 진행으로 세어도 두 지점이 같은 방향인 비교에서는 HOME 시간 초과가 있었다. S1에서 출발점 쪽을 보게 한 별도 비교에서는 S1 근처에서 회전 방향이 반복해서 바뀌며 기한을 넘었다. 정체 검사를 끄거나 타임아웃을 연장하지 않았다.
- S1을 +Y로 지정하자 각 구간의 Nav2 결과는 성공이었다. 초기 설정의 월드 위치 오차는 S1 0.1059m, HOME 0.1127m로 두 곳 모두 A의 0.08m 기준을 넘었다. 방향 오차도 각각 0.1744rad, 0.1815rad로 0.10rad를 넘었다.

| S1 +Y, 더 좁은 정차 허용 오차 | S1 위치 / 방향 오차 | HOME 위치 / 방향 오차 |
|---|---|---|
| 비교용 사본 | 0.0460m / 0.0257rad | 0.0514m / 0.0500rad |
| 왕복 검사에 A 기준을 적용한 실행 | 0.0450m / 0.0190rad | 0.0471m / 0.0386rad |
| 종료 중 수신 집계를 분리한 뒤 재실행 | 0.0461m / 0.0160rad | 0.0466m / 0.0293rad |

마지막 실행에서 `--round-trip`은 두 구간 종료 후 늦은 비영 입력 0건을 기록했다. 별도 `--interrupt`에서 마지막 전달부터 0 출력까지 167.9ms가 걸렸다. 복구 직후 1건을 거절했고 마지막 목표의 정지 확인 이후 종료 처리 중 6건이 추가로 들어와 모두 차단했다. 수신 시점만으로 송신 시점이나 지연의 원인을 확정할 수 없다. 앞선 비교에서는 이 시점의 입력을 두 목표 사이의 입력으로 잘못 분류해 실행이 실패했고 이후 종료 구간을 분리했다.

소수의 비교 실행이며 한 가지 변경의 효과로 단정할 수 없다. 방향과 회전 여유를 함께 정해야 한다. HTTP를 통과하는 [BENCH](../classroom_prep/real_field/README.md)와 이 실험은 별개다. 이 실험은 Nav2 액션부터 Gazebo까지 확인한다. 실측 좌표, E의 화면, 실차 드라이버, 적재·인계는 사용하지 않는다.

## 중단 시각 확인

속도 명령을 처리하기 전 매번 전체 발행·구독 경로를 확인한다. 그 조회 전후와 ROS 콜백 대기 전후에 기존 만료 기준을 검사한다. `spin_once`에 요청하는 대기 시간은 10ms와 두 시계에서 가장 먼저 닿는 명령·센서·목표 기한 중 짧은 값이다. 이미 시작한 동기 조회나 콜백이 늦게 끝날 수 있으므로 실제 정지 시간의 상한으로 쓰지 않는다.

검증 결과 JSON의 `timing`을 확인한다. 검증 중 예외가 발생하면 표준 오류의 예외 설명에도 정지 사유, 출력 횟수, 상대 시간만 담은 JSON 한 줄이 붙는다. `--log`는 별도의 Gazebo·Nav2 실행 기록이다.

- 모든 시험에서 명령 콜백 진입과 경로 조회 직후에 원래 헤더로 유효 기한을 계산하고 더 이른 값을 적용한다. 실행기가 조회 중에 `/clock`을 갱신하지 못해도 기한을 늘리지 않는다. 같은 지연을 두 번 차감하지 않는다. DDS 송수신 시각이 제공되면 `max_source_to_receive_ms`, `max_receive_to_callback_ms`를 진단용으로만 기록한다.
- `phase`는 최초 만료를 발견한 곳이다. `spin_ms`는 마지막 콜백 대기·처리 구간, `graph_ms`는 마지막 속도 경로 조회 구간이다. 조회가 직전 콜백에서 수행됐을 수도 있어 두 시간을 합산하거나 지연 원인으로 단정하지 않는다.
- 명령 만료 시 `expired_wall`과 `expired_sim`을 구분한다. `effective_wall_budget_ms`는 전달 지연을 차감한 단조 시계 기준 유효 시간이다. `since_valid_wall_ms`와 `duplicates_since_valid`는 마지막 유효 명령 이후 경과 시간과 중복 횟수다.
- 센서 이상 시 `sample_wall_ms`·`sample_sim_ms`는 관측 나이를 나타낸다. `phase=sample`이면 수신 간격 `wall_gap_ms`와 원본 시각 간격 `stamp_gap_ms`를 본다. 중복·역행과 수신 공백을 구분한다.

## 실행

Ubuntu 24.04 ARM64 UTM, ROS 2 Jazzy, Gazebo Harmonic 8.15, Nav2 bringup 1.3.14, nav2_minimal_tb3_sim 1.0.1, ros_gz_bridge 1.0.25에서 시험했다. RPP 플러그인, xacro와 [공항 SIM](../airport_sim/) 의존성이 필요하다. 다른 작업에서 사용하지 않는 로컬 ROS 도메인 60~79 중 하나를 택한다. 속도 명령이 필요한 어떤 실물 장치도 연결하지 않는다. 저장소 루트의 새 터미널에서 실행한다.

```bash
set -e
source /opt/ros/jazzy/setup.bash
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY GZ_RELAY
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=76 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 GZ_IP=127.0.0.1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=2
work=$(mktemp -d)
export ROS_LOG_DIR="$work/log" ROS_HOME="$work/ros"
python3 -m pytest -q experiments/nav2_guard_sim
python3 -m experiments.nav2_guard_sim.trial --log "$work/goal.log"
python3 -m experiments.nav2_guard_sim.trial --interrupt --log "$work/loss.log"
python3 -m experiments.nav2_guard_sim.trial --round-trip --log "$work/round.log"
```

실행기는 매번 임의의 Gazebo 파티션을 만들고 처음 3초간 다른 ROS 노드가 보이면 거부한다. `use_sim_time`만으로 격리하지 않는다. 공개 월드의 실시간 배율 목표는 1.0이다. 하위 목표의 종료 대기가 실패하면 현재 구간 전체 상태와 취소 직전 활성 목표의 상태를 구분해 남긴다. 지연으로 검사에 실패하면 로그와 부하를 먼저 확인한다.

**적용 범위**는 공개 SIM 한 구간의 속도 전달과 정지·잠금이다. 공통 Nav2 설정, 기존 MPPI 비교 결과, 펌웨어, 기본 브링업을 바꾸지 않는다. 실제 적용에는 C·D의 기체별 구동·통신·제동 검토와 별도 실험이 필요하다. 실차 연속 주행 승인이나 실기 제동 시간의 근거로 사용하지 않는다.

## 비공개 지도에서 5개 지점 순환

`--circuit`은 별도 로컬 SIM 화면에서 한 번 출발시켜 HOME → S1 → S2 → G1 → G2 → HOME을 검증한다. A의 Gazebo 전용 화면이며 E의 운영 화면, 물류 상태 처리, 실차 승인 경로와 분리되어 있다. 저장소 밖에 원본 지도와 [후보 JSON](../classroom_prep/map/README.md)을 준비한다. 위와 동일하게 Jazzy를 불러온 후 저장소 루트에서 실행한다.

```bash
umask 077
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY GZ_RELAY FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE ROS_SUPER_CLIENT
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 GZ_IP=127.0.0.1
export PYTHONPATH="$PWD:$PYTHONPATH"
# MAP, DRAFT는 비공개 입력 파일, OUT은 아직 없는 새 디렉터리의 절대경로
export ROS_LOG_DIR="$OUT/log" ROS_HOME="$OUT/ros"
python3 -m experiments.nav2_guard_sim.trial --log "$OUT/stack.log" --circuit "$MAP" "$DRAFT" "$OUT"
# 종료 코드 0 확인 후 분석
python3 -m experiments.nav2_guard_sim.audit_circuit "$OUT/result.json"
```

- 출력되는 루프백 URL을 같은 VM의 브라우저에서 열고 출발 대기 후 120초 이내에 주행 시작을 누른다. 사용자가 좌표나 속도를 지정할 수 없다. 페이지를 닫으면 주행이 자동으로 취소되지 않는다. 정지 버튼은 시험 전체를 중단한다. 완료 화면 후 종료 로그와 프로세스 종료 코드까지 대조한다. 지도 복사본, 경로, 화면, 로그는 공개하지 않는다.
- 박스를 시험하려면 위 실행에 `--obstacle X Y 폭 깊이 높이`를 추가한다. 중심 X·Y 및 세 변은 지도 축 기준 m다. 점유 셀만 벽으로 만들고 박스는 Gazebo에만 둔다. 미확인 영역은 NavFn에서 금지한다. AMCL로 위치를 추정하고 NavFn Dijkstra가 전역 경로를 갱신한다. RPP는 지역 비용 지도에서 충돌을 검사하며 경로를 추종한다. RPP가 독자적으로 우회 경로를 탐색하는 실험은 아니다.
- 연속 구간에만 목표당 75초를 적용한다. 제어 25Hz, 평활화 50Hz, 오도메트리·IMU 100Hz를 물리 갱신 간격 10ms의 정수배 주기로 맞췄다. 목표 실시간 배율 1.0, AMCL 빔 건너뛰기와 정차 허용값 0.020m·0.04rad를 사용한다. 최종 판정은 Gazebo 월드의 별도 관측으로 0.08m·0.10rad 이내여야 한다. 기존 두 시계의 명령 만료와 정지·하위 목표 종료 검사는 유지한다.
- AMCL용 `/guard_sim/likelihood_map`은 정적 `/map`의 각 셀을 가로·세로 4분할해 같은 값을 복제한다. 원점, 물리 범위와 미확인 셀을 보존한다. 거리장 계산에 쓰는 격자를 세분화할 뿐 원본 측량 정밀도는 그대로다. 원본 파일과 전역 계획 지도는 바꾸지 않는다. Gazebo의 월드 자세는 오차 판정에만 사용한다.
- HOME 도착 직전 방향을 반복 수정한 사례가 있어 SIM의 RPP 회전 가속도 설정을 0.8rad/s²로 낮췄다. 임시 행동 트리에서 1Hz마다 목표가 바뀌지 않았고 map 좌표계에서 목표와 8cm 이내이며 기존 경로가 유효한 경우만 경로를 유지한다. 조건이 맞지 않으면 기존 계획기로 다시 계산한다. 8cm는 경로 교체를 판단하는 범위다. 실제 도착에는 기존 FollowPath 성공과 정지·월드 오차 검사를 모두 요구한다.
- 분석기는 월드 표본의 누적 이동과 회전량, 표본별 거리/0.03과 회전량/0.10 중 큰 값을 합한 낙관적 소요 시간을 계산한다. 이 값도 105초 이상이면 거리 제한만 바꿔서는 같은 동선을 재현할 수 없다. 박스 거리는 표본의 기체 중심과 박스 사이 거리다. 외곽·배선 여유나 실제 제동 거리를 의미하지 않는다. 실행 가능한 설정이나 승인을 생성하지 않는다.

### 반복 실행과 지연 구분

같은 환경에서 Playwright와 Chromium을 준비한다. 좌표와 출력 위치는 비공개로 둔다. `SERIES`는 새 디렉터리이고 `X`, `Y`는 S2 → G1의 박스 없는 주행 궤적 위에 있는 시험용 중심 좌표다.

```bash
python3 -m experiments.nav2_guard_sim.repeat "$MAP" "$DRAFT" "$SERIES" \
  --obstacle "$X" "$Y" 0.5 0.5 0.5
```

- 빈 경로와 박스를 번갈아 두 번씩 실행한다. 매번 새 Gazebo 파티션에서 실제 Chromium 화면을 눌러 시작한다. 첫 중단에서 실패하는 것이 기본이다. 각 회차의 5개 목표, 도착과 정지, 종료 코드, 로그 오류와 [구간 한도 추정](../classroom_prep/real_field/budget_trace.py)을 대조한다. 각 쌍에서 S2 → G1의 월드 중심 궤적이 원래 박스 면적을 통과했고 설치 후 비켜 갔는지 검사한다. 충돌 여유를 보증하는 시험은 아니다.
- `--recover`를 붙인 별도 시험에서는 단조 시계 기한이 만료되고 해당 SIM 시각 기준으로 50ms 이상 여유가 있던 지연을 구분한다. 0 출력, 기존 NavigateToPose와 활성 FollowPath의 취소·종료, 오도메트리와 월드 정지를 확인한 경우에만 화면에 새 요청을 허용한다. 브라우저가 해당 차례의 요청 버튼을 한 번 누른다. 최대 2번까지 같은 목적지를 새 목표 ID로 요청하며 구간 기한과 전체 궤적은 초기화하지 않는다. 각 시도는 자기 명령과 이동 기록만 사용한다. 운영 관제나 REAL에서 자동 재시작하지 않는다.
- `result.json`의 `state.interruptions`에는 중단한 구간, 표본 위치, 지연 수치와 종료 근거가 남는다. 복구 후 완료는 무중단 성공과 구분한다. 구간별 `timing`의 최대 명령 갱신 간격, 경로 조회, DDS 발행~수신, 수신~콜백 지연을 분리했다. DDS 시각은 제공되는 경우 진단에만 쓰고 명령의 원본 시각과 유효시간을 바꾸지 않는다.
- Gazebo는 실행기가 직접 관리한다. 마지막 정지 이후 Nav2와 위치 추정을 종료하고 ROS 브리지를 닫은 뒤 해당 파티션의 Gazebo 서버를 종료한다. 프로세스 오류가 발생하면 화면에서 복귀가 확인돼도 실패다.
