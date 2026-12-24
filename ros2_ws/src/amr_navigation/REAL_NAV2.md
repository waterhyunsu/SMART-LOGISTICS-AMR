# D · 실차 Nav2 종료 근거, 설정 초안과 목적지 등록 절차

**12월 24일 · D 홍근태 · PR #63(20fe896) 기준 오프라인 검토**

- 실차·공용 PC 접속, 기체 구동, 공용 설정 변경은 하지 않았다.
- A의 `mission_manager`·`nav2_guard_sim`·`real_field` 코드와 C의 구동 제한은 바꾸지 않았다.
- 이 환경에는 ROS 2·Gazebo가 없어 SIM 재실행은 못 했다. **[미확인]**
- 표기: **[설정]** 파일 값 · **[SIM]** A의 Gazebo 기록 · **[실기]** 현장 관측 · **[가설]** 검증 전 판단

## 1. PR #63 검토 의견

| # | 위치 | 의견 |
|---|---|---|
| 1 | `nav2_guard_sim/trial.py` `command()` | 종료·구간 사이 입력을 크기만 보고 센다. 수신 단조 시각, SIM 시각, **헤더 시각**, v·w를 함께 남기면 아래 2절 가설을 바로 판별할 수 있다. 기록은 [tail 분류기](#4-검증-방법) CSV 형식을 제안한다. |
| 2 | 같은 곳, 구간 사이 `nonzero command between goals` | S1 SUCCEEDED 직후에도 smoother의 감속 꼬리가 0이 아닌 값으로 들어올 수 있다. 회전 0.5 rad/s · 감속 1.0 rad/s²면 최대 9틱이다. 12/23의 "구간 사이 입력 오분류"와 같은 원인일 가능성이 있다. 크기 대신 **헤더 시각 규칙**(2절)으로 꼬리와 새 명령을 나누고, 두 경우 모두 전달하지 않는 방식을 권한다. |
| 3 | `world.launch.py` | 5개 노드 stamped, docking→`cmd_vel_nav` 리매핑, smoother→collision_monitor 경로는 설정상 맞다. 실차는 출력이 `/guard_sim/checked`가 아니라 `cmd_vel`이어야 한다. 이 값은 [설정 초안](config/nav2_real_overrides.yaml)에 고정해 검사한다. |
| 4 | `default_cancel_timeout: 500` | 20 Hz 제어 주기 근거는 실차에도 같다. SIM 전용으로 남기고, 실차 적용은 A 판단이 필요하다. **[초안-팀합의필요]** |
| 5 | `real_field` `Observation.no_active_goal / no_pending_dispatch` | D가 채울 값의 근거를 [stop_evidence.py](amr_navigation/stop_evidence.py)로 구현했다(3절). 토픽이 조용한 것만으로는 참이 되지 않는다. |
| 6 | `mission_manager/stop_window.py` 각속도 0.001 rad/s | 12/21 보정 **전** 실차 `/odom` 51표본 중 34개가 0.001 rad/s 이상(최대 0.00245)이었고, 연속 정지는 최대 3표본이었다. 이 값으로는 2초 연속 확인이 불가능하다. 12/22 편향 보정본에서는 확인됐다는 A 기록과 맞으므로, **보정된 `/odom`이 실제로 배포·기동되는지** 출발 전 점검 항목에 넣기를 권한다. 기준값 자체는 A 소유라 바꾸지 않았다. |
| 7 | 왕복 설정 0.04 m / 0.05 rad | Nav2 허용 오차보다 월드 오차(약 4.6 cm)가 컸다. 위치 추정과 월드 사이 차이가 비슷한 크기라는 뜻이다. 실차는 AMCL 오차가 더 클 수 있어, 그대로 쓰면 목표 근처 반복 회전 위험이 있다. 5절에 따로 정했다. |

## 2. 지연 명령 원인 분석

**관측 [SIM]:** `--interrupt`에서 복구 직후 비영 입력 1건 거절, 마지막 목표 정지 확인 뒤 종료 처리 중 6건 차단.

### 2-1. 복구 직후 1건 — 지연 송신이 아니라 의도된 잠금 근거 [설정 기준 판단]
- 이 시험은 Nav2를 끊지 않고 **guard_trial이 입력을 550 ms 무시**만 한다.
- 그동안 controller_server와 smoother는 정상 주행 중이라고 보고 새 명령을 계속 만든다.
- 무시 구간이 끝난 뒤 처음 들어온 새 시각의 명령이 거절된 것이다. 같은 세션을 다시 열지 않는다는 설계를 확인한 결과다.
- 실차 의미: 무선 단절 동안에도 PC의 Nav2는 명령을 만든다. 복구 직후 첫 명령을 막는 건 기체 쪽 감시(C·A 연속 판정기)의 역할이다.

### 2-2. 종료 중 6건 — velocity_smoother의 OPEN_LOOP 감속 꼬리 **[SIM 확인 · 12/24 공용 PC 1회]**

**12/24 기록:** 공용 PC(Jazzy, 도메인 76 격리)에서 `sim_trace --interrupt` 1회를 실행했다. 검사 입력의 헤더 시각을 기록했다.

| 종료(CANCELED) 이후 | 헤더 시각 | v, w | 판정 |
|---|---|---|---|
| +1.8 ms | 새 시각 | 0.16, 0.093 | 취소 전 송신 중이었는지는 [미확인]. 상태 토픽과 명령 토픽은 서로 순서가 보장되지 않는다 |
| +41 ms | 새 시각(제어기 0 수신) | 0.135, 0.043 | 꼬리 1틱. v −0.025, w −0.05 |
| +93~311 ms | **같은 시각 5회** | 0.110 → 0.010, 0 | 꼬리 2~6틱. 0.025씩 감소 |
| +361 ms | 새 시각 | 0, 0 | 정확히 0 도달 |

- 같은 시각으로 감소한 꼬리는 6틱이다. A 기록의 "종료 중 6건"과 같다.
- 가속, 방향 전환, 0 도달 뒤 재출발은 없었다. 분류 결과는 위반 0건, `late_after_window` 0이다.
- 같은 실행에서 trial은 Nav2 종료 시 각 노드가 SIGINT 뒤 5초 안에 끝나지 않아 SIGTERM으로 넘어간 `[ERROR]` 줄 때문에 최종 실패를 보고했다. 검증 함수는 통과한 뒤였다. 종료 오류가 있는 실행의 전체 판정은 실패로 유지한다. 개별 프로세스별 원인은 [미확인]이다.

**12/24 추가 3회 (같은 공용 PC, `sim_trace`):**

| 시험 | 종료 | 비영 꼬리 | 0 도달 | 위반 | 창(1 s) 이후 비영 |
|---|---|---|---|---|---|
| 정상 도착 | SUCCEEDED | 10 | 예 | 0 | 0 |
| 왕복 S1 | SUCCEEDED | 10 | 예 | 0 | 1 (다음 HOME 목표의 첫 명령) |
| 왕복 HOME | SUCCEEDED | 9 | 예 | 0 | 0 |
| 취소 | CANCELED | 6 | 예 | 0 | 0 |

- 성공 뒤 꼬리는 정차 방향 회전 0.5 rad/s가 0.05씩 줄어드는 9틱이다. 종료 직전에 출발한 명령이 붙으면 10틱이 된다. 약 0.5 s 안에 0에 닿고 재출발은 없다.
- 세 실행 모두 trial 검증은 통과했다. 마지막 실패는 종료 시 SIGTERM 전환 `[ERROR]` 때문이다. 그 밖의 `[ERROR]`는 없었다.
- 메시지별 발행자 GID: 이 PC의 rclpy 콜백에서 `publisher_gid`를 얻지 못했다(`publishers: 0`). **[미확인]** 그래프의 발행·구독 경로 검사는 개별 메시지의 송신자를 증명하지 않는다.

아래는 원래 가설과 근거다.
Jazzy velocity_smoother의 동작(소스 기준):
- OPEN_LOOP에서는 현재 속도로 **자기 직전 출력**을 쓴다. 기체가 실제로 이미 멈췄는지는 모른다.
- 목표가 0으로 바뀌면 바로 0을 내지 않고 `max_decel` 한도 안에서 한 틱씩 줄인다. 입력이 끊겨 `velocity_timeout`에 걸렸을 때도 같다.
- `stamp_smoothed_velocity_with_smoothing_time=false`이면 출력 헤더 시각은 **마지막 입력의 시각을 그대로** 쓴다.

계산:

| 항목 | 값 |
|---|---|
| SIM 직전 출력 | 0.16 m/s (desired_linear_vel) |
| 감속 한 틱 | 0.5 m/s² ÷ 20 Hz = 0.025 m/s |
| 0이 되기 전 비영 출력 | 0.135, 0.110, 0.085, 0.060, 0.035, 0.010 → **6틱 (약 0.3 s)** |

- 관측된 6건과 정확히 맞는다. guard_trial이 바퀴만 0으로 만든 동안 smoother는 0.16을 내고 있다고 믿고 있었다.
- 취소 뒤 controller의 0을 받으면서 꼬리가 시작된다. `run_leg`가 끝난 뒤(`handle=None`)에 도착한 꼬리는 `shutdown_nonzero_rejected`로 집계된다.
- 추가 왕복 관측에서도 회전 감속 중 비영 입력이 남았다. 종료 단계별로 집계 범위가 다르다.

**판별 기준:** 다음 셋을 대조한다. 근거가 빠지면 감속으로 확정하지 않는다.
1. 발행자가 velocity_smoother(또는 그 출력을 넘긴 collision_monitor)다.
2. 헤더 시각이 이미 본 상위(`/cmd_vel_nav`) 명령 시각과 같고, 그보다 새롭지 않다.
3. 크기가 매 틱 줄고, 방향이 그대로이며, 감속 한도로 계산한 틱 수 안에 정확히 0에 닿는다.

**실차 영향:** 꼬리는 줄어드는 값이라 재출발은 아니다. 하지만 종료 뒤 0이 아닌 값이 들어오는 건 맞으므로 **전달하지 않는 것이 원칙**이다. 기체 감시기는 종료 이후 계속 0을 유지해야 한다. 실제 연동은 [미확인]이다. D는 꼬리가 끝나 정확히 0에 닿았다는 근거를 A에 넘긴다.

**대안 [초안-팀합의필요]:**
- smoother를 `CLOSED_LOOP`(odom 기준)로 바꾸면 이미 멈춘 기체에서는 꼬리가 0틱에 가깝다. 대신 odom 지연·잡음에 따른 출발 응답 변화가 생긴다. 별도 SIM 비교 후 결정한다.
- 감속 한도를 키우면 꼬리가 짧아진다. 하지만 이건 C의 구동 정책 영역이라 손대지 않았다.

## 3. 종료 근거 연동 (`stop_evidence.py`)

`StopEvidence(goal_id, decel_lin, decel_ang, frequency, downstream=('smoothed','checked'))`
- `children.record(action, status_gid, [(goal_id, status)])`: FollowPath, spin, backup, drive_on_heading, assisted_teleop, wait, dock/undock 상태를 입력한다.
  - 상태 발행자 GID는 처음 본 값으로 고정한다.
  - 부모 종료 뒤 새 하위 목표가 생기거나 종료된 목표 상태가 바뀌면 위반이다.
- `upstream(stamp_ns, v, w, received, publisher_gid=gid)`: `/cmd_vel_nav`. 부모 종료 뒤 0이 아닌 값이 오면 위반이다.
- `downstream(name, ..., publisher_gid=gid)`: `/cmd_vel_smoothed`, `/cmd_vel`. 2절 규칙으로 꼬리와 새 명령을 나눈다.
- `parent_terminal(received, publisher_gid=gid)`는 바인딩한 부모의 활성과 종료를 순서대로 관측한 뒤 호출한다. FollowPath 활성 상태도 실제로 관측해야 한다. 각 경로의 GID 누락·변경은 잠금을 유지한다.
- `report(now, local_queue_empty=...)` → A의 `Observation` 값:
  - `no_active_goal`: 부모 종료, 모든 하위 목표 종료, 위반 0일 때만 참이다.
  - `no_pending_dispatch`: 여기에 더해 꼬리가 정확히 0에 닿은 뒤 2주기(0.1 s) 동안 비영 입력 0건이고, D 로컬 송신 대기열이 비어 있어야 참이다.
- 시간 예산: 꼬리 최대 약 0.55 s(0.16 m/s·0.6 rad/s 기준 11틱)에 정적 확인 0.1 s를 더해도 A의 하위 종료 확인 기한 2 s 안에 들어간다. 그다음 A의 `StopWindow`(2 s, 10표본)가 시작된다.
- `odom_gid`: A는 바인딩 시 유일한 `/odom` 발행자 GID를 고정하고, 표본마다 `owner.odometry(msg, bytes(info.publisher_gid))`로 대조한다. D는 같은 실행 루프에서 받은 `MessageInfo.publisher_gid`를 그대로 넘긴다. 발행자 수가 1이 아니면 `odom_gid`를 비워 출발이 막히게 한다.
- **ROS 연결:** [stop_observer.py](amr_navigation/stop_observer.py)의 `Nav2StopObserver(node, ...)`가 담당한다. **[초안-팀합의필요]**
  - A 실행 루프의 기존 노드에 구독만 추가한다. 새 노드나 발행자는 만들지 않는다.
  - 구독 대상: 상위·하위 액션 상태, `cmd_vel_nav`·`cmd_vel_smoothed`·`cmd_vel`, `odom`(발행자 GID와 함께 `on_odom`으로 전달).
  - 쓰는 법: `bind(goal_hex)` 뒤 `report(local_queue_empty=...)`를 읽는다. `odom_gid()`는 발행자가 정확히 1개일 때만 GID를 돌려준다.
  - nav2_guard_sim에는 붙이지 않는다. 그 trial은 속도 경로의 구독자 수를 1로 검사하기 때문이다.

## 4. 검증 방법

- **오프라인 (이번 PR):**
  - `PYTHONPATH=ros2_ws/src/amr_navigation python3 -m pytest -q ros2_ws/src/amr_navigation/test/test_stop_evidence.py ros2_ws/src/amr_navigation/test/test_real_params.py` → 23건 통과
  - 기존 `nav2_guard_sim`, `classroom_prep/map`, `real_field/test_navigation.py`는 Python 3.13에서 179건 통과
  - FastAPI 의존 `real_field` 테스트 2개와 rclpy 의존 기존 D 테스트는 이 환경에 패키지가 없어 실행하지 않았다. **[미확인]**
- **SIM 재현 (Jazzy+Gazebo, trial.py 수정 없이):**
  - [sim_trace.py](amr_navigation/sim_trace.py)가 A의 trial을 감싼다. 같은 노드에서 검사 입력(`/guard_sim/checked`)의 헤더 시각·v·w·발행자 GID와 목표 종료 상태를 기록한다. 분류 결과의 `publisher_changed`가 참이면 같은 목표 중 발행자가 바뀐 것이다.
  - 속도 경로에 노드·발행자·구독자를 추가하지 않아서 trial의 경로 검사가 그대로 유지된다.
  ```bash
  export PYTHONPATH="$PWD:$PWD/ros2_ws/src/amr_navigation:$PYTHONPATH"
  python3 -m amr_navigation.sim_trace --interrupt --log "$work/loss.log" --trace "$work/loss.csv"
  python3 -m amr_navigation.stop_evidence "$work/loss.csv" --decel-lin 0.5 --decel-ang 1.0 --frequency 20
  ```
  - 목표마다 `tail_nonzero`, `reached_zero`, `violations`, `late_after_window`를 출력한다.
  - 검사 입력만 기록하면 감속 형태와 0 도달만 확인한다. 상위 명령이나 개별 GID가 없으면 `settled=false`다. 다음 목표의 입력은 목표 UUID와 함께 구별한다.
  - `violations`나 `late_after_window`가 0이 아니면 그 행이 실제 지연 송신 후보다.
- **12/24 공용 PC 실행 결과** (Ubuntu 24.04 x86_64, Jazzy, 도메인 76 격리, 기체 미연결):

| 시험 | 결과 |
|---|---|
| Gazebo `sim_trace` 정상 도착·왕복·취소 | trial 검증 통과. 종료 뒤 꼬리 분류 위반 0건(2-2절 표). 최종 판정은 종료 지연 `[ERROR]` 때문에 실패로 표시됨 |
| A BENCH `bench_navigator` | `exit=0`. S1 ARRIVED, 별도 HOME ARRIVED, S1 도중 취소 CANCELED. 목표 UUID 3개가 서로 달랐고 속도 발행자 0개 |
| `pytest experiments/classroom_prep/real_field` | 126 passed. 재승인, 결과 유실 검토 잠금, 중복 취소, 늦은 하위 목표 포함. FastAPI·Uvicorn·httpx는 `~/d_work/venv`에만 설치했고 시스템 설정은 바꾸지 않았다 |

- **D 초안 당시 미확인 항목**
  - 실패(ABORTED) 시나리오: SIM에 장애물 주입이 없다. A와 상의가 필요하다.
  - 메시지별 발행자 GID: rclpy에서 얻지 못했다.
  - `stop_observer`를 실제 노드에 연결해 실행하는 것.
  - 실차 시험 전부.
  - 모두 **[미확인]**이다.

**A 인수 검증 (UTM ARM64, Jazzy)**

- `sim_trace`에서 두 인자 콜백으로 메시지 정보를 받고, 기존 단일 인자와 순회 시험용 두 인자 함수를 각각 한 번만 호출한다. 수신 정보에 GID가 없는 환경에서는 값을 비워 둔다.
- 격리 Gazebo 취소 1회에서 종료 후 비영 7건과 0 도달을 관측했다. 취소와 정상 종료를 모두 확인했고 공용 PC의 종료 오류는 이 실행에서 재현되지 않았다. 상위 명령과 메시지 GID가 없어 송신자 판정은 [미확인]이다. `trial.verify` 성공 뒤에도 종료 오류가 나면 전체 실행은 실패다.
- 설치된 Jazzy 기본 파일에 중첩 코스트맵까지 적용해 15개 설정을 읽었다. 도킹 리매핑과 현장 적용은 별도 확인 대상이다.

## 5. 도착 설정 검토와 실차 설정안

| 항목 | SIM 왕복 [SIM] | 실차 초안 [초안-팀합의필요] | 이유 |
|---|---|---|---|
| 진행 판정 | PoseProgressChecker 0.5 m·10 s·0.5 rad | 0.08 m·10 s·0.5 rad | 정차 방향 맞추기 위한 제자리 회전을 정체로 보지 않는다 |
| 정차 허용 | 0.04 m / 0.05 rad | **0.05 m / 0.08 rad** | A 수용 기준 0.08 m/0.10 rad 안에서 AMCL 오차 여유를 둔다. 너무 좁으면 바퀴 양자화(FIELD_STATUS 급회전 사례) 때문에 목표 근처에서 반복 회전할 위험이 있다 |
| RPP | 0.16 m/s, 회전 0.5 rad/s, stateful | 0.03 m/s, 회전 0.10 rad/s, stateful, 후진 금지 | SIM 감시 상한보다 낮게 둔다. C의 v5 정책(단일 직진 또는 회전, 1초 제한)이 곡선 주행을 허용하지 않으면 적용할 수 없다 **[미확인]** |
| smoother | OPEN_LOOP, 0.2 s 타임아웃 | 같음, 상한 0.03/0.10 | 2절 꼬리 분류를 그대로 쓴다 |
| 출력 경로 | collision_monitor → `/guard_sim/checked` | collision_monitor → `cmd_vel`, 5개 노드 TwistStamped | 기체 `enable_stamped_cmd_vel=True` [실기] |
| 플래너 | GridBased NavFn, use_astar=false | 동일, 미탐색 셀 금지·목표 허용 반경 0 | B 선정 기준 |
| 차체 반경 | 0.22 m | 0.22 m **[미확인]** | 상판 장착 후 실제 외곽으로 교체 |

**적용 조건** — 도킹 서버의 `cmd_vel → cmd_vel_nav` 리매핑은 런치에서 별도로 적용하고, 감시기를 우회하는 경로가 없는지 확인한다. 설정 파일만으로는 출발할 수 없다.

**생성** — 실차용 파라미터 파일은 저장소 밖에 만든다. 생성기는 stamped·use_sim_time·플래너·속도 상한·출력 토픽·후진 금지 중 하나라도 어긋나면 파일을 만들지 않는다.
```bash
python3 -m amr_navigation.real_params /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml ~/moveit_private/nav2_real.yaml
```

## 6. 목적지 등록과 AMCL 실측 절차 (A 지정 후)

**원칙**
- 위치는 A가 [초안 도구](../../../experiments/classroom_prep/map/README.md)로 지정한다.
- D는 그 위치에 기체를 두고 AMCL 값을 실측한다.
- 초안 좌표, 도면 좌표, HOME≈(0, 0)은 실측값으로 입력하지 않는다.
- 결과는 전부 비공개로 보관한다.

1. **사전 조건:** C의 고정·정지 수단 확인, 현장 승인, 보정된 `/odom` 기동 확인(1절 6번).
2. **위치 추정만 실행 (주행 노드 없음)**
   ```bash
   source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=3 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
   m=~/maps/classroom_20261218_r01
   sha256sum $m/map.yaml $m/map.pgm   # 12/18 공유값과 같아야 함
   ros2 launch nav2_bringup localization_launch.py map:=$m/map.yaml \
     params_file:=$HOME/moveit_private/nav2_real.yaml use_sim_time:=false
   ros2 topic info /cmd_vel --verbose  # 발행자 0이어야 함
   ```
3. **초기 위치:** HOME에 기체를 A가 정한 방향으로 둔다. RViz `2D Pose Estimate`로 지정한다. 스캔이 지도 벽과 겹치는지 확인한다.
4. **지점마다 측정:** 승인 범위에 따라 기체를 옮긴다(손으로 옮기거나 승인된 저속 teleop). 1초 이상 정지한 뒤 측정한다.
   ```bash
   for i in 1 2 3 4 5; do timeout 3s ros2 topic echo /amcl_pose --once --field pose; done
   ```
   - 위치 공분산 x·y가 각각 0.0025(약 5 cm) 이하일 때만 쓴다. yaw는 `atan2(2(wz+xy), 1-2(y²+z²))`로 구한다.
   - 다섯 번의 위치 평균과 yaw 원형 평균을 기록하고, 흩어짐이 2 cm 또는 0.03 rad을 넘으면 다시 잰다.
   - 기체 둘레와 벽·나르고 구역 사이 여유, 회전에 필요한 공간도 같이 적는다.
5. **파일 작성:** 저장소 밖 비공개 폴더에서 `waypoints.template.txt`를 복사해 HOME·S1·S2·G1·G2를 채운다. 못 잰 지점은 `null`로 둔다.
6. **독립 검사 (저장소 루트에서)**
   ```bash
   python3 experiments/classroom_prep/map/check_map.py "$m/map.yaml" ~/moveit_private/waypoints.yaml > ~/moveit_private/d.json
   ```
   `file_check=OK`인지 확인한다. waypoints와 d.json은 A에게 **비공개**로 전달한다. A는 `prepare_pair --files`·`reconcile --files`로 대조한다.

## 7. 남은 실차 시험 (승인 후)
1. 위치 추정만 켠 상태에서 HOME·S1 실측 → waypoints·d.json 전달
2. 실차 Nav2(초안 설정) 기동 후 `/cmd_vel_nav`·`/cmd_vel_smoothed`·`/cmd_vel` 발행·구독 타입과 GID 확인 (점검표 C 7행)
3. S1 한 구간: 수락 → 이동 → 도착 오차 → 꼬리 0 도달 → 하위 목표 종료 → 양륜 정지, 이후 새 목표로 HOME
4. 취소 1회: 꼬리 틱 수·시각을 분류기로 확인하고 재출발 0건 확인
