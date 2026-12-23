# Nav2 연속 명령과 단절 후 잠금 시험

A의 **Gazebo 전용 실험**이다. 공항 SIM의 공개 월드와 Waffle 모델에서 목표 한 건의 수명에 맞춰 곡선 명령을 받아들인다. 실차용 포트, 승인 신호, 주행 모드는 없다. [실차용 시험 드라이버](../command_watchdog/)는 기존의 1초 제한과 단일 직진 또는 회전 정책을 유지한다. 두 코드를 이어서 실행하지 않는다.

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

## 중단 시각 확인

속도 명령을 처리하기 전 매번 전체 발행·구독 경로를 확인한다. 그 조회 전후와 ROS 콜백 대기 전후에 기존 만료 기준을 검사한다. `spin_once`에 요청하는 대기 시간은 10ms와 두 시계에서 가장 먼저 닿는 명령·센서·목표 기한 중 짧은 값이다. 이미 시작한 동기 조회나 콜백이 늦게 끝날 수 있으므로 실제 정지 시간의 상한으로 쓰지 않는다.

검증 결과 JSON의 `timing`을 확인한다. 검증 중 예외가 발생하면 표준 오류의 예외 설명에도 정지 사유, 출력 횟수, 상대 시간만 담은 JSON 한 줄이 붙는다. `--log`는 별도의 Gazebo·Nav2 실행 기록이다.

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
```

실행기는 매번 임의의 Gazebo 파티션을 만들고 처음 3초간 다른 ROS 노드가 보이면 거부한다. `use_sim_time`만으로 격리하지 않는다. VM의 처리 여유를 위해 물리 엔진의 실시간 배율 목표를 0.8로 설정했다. 지연으로 검사에 실패하면 로그와 부하를 먼저 확인한다.

**적용 범위**는 공개 SIM 한 구간의 속도 전달과 정지·잠금이다. 공통 Nav2 설정, 기존 MPPI 비교 결과, 펌웨어, 기본 브링업을 바꾸지 않는다. 실제 적용에는 C·D의 기체별 구동·통신·제동 검토와 별도 실험이 필요하다. 실차 연속 주행 승인이나 실기 제동 시간의 근거로 사용하지 않는다.
