# MOVEIT 공항 시뮬레이션

![MOVEIT 공항 SIM의 HOME·수거 거점·탑승구 13개 배치](assets/preview.png)

[전방 장애물 대기·재개 실험과 재현 절차](obstacle_wait/README.md)

[초기 4건과 주행 중 추가 1건의 계획 거리·실제 주행 거리 및 원본 궤적](results/README.md)

첨부 도안의 중앙 홀과 좌우 분기·끝단에서 착안한 가상 공항이다. 실제 시설 도면·축척 대신 TurtleBot3의 통로 여유와 경로 비용 비교를 기준으로 배치했다. 중앙 HOME, 수거 거점 S1~S4, 탑승구 역할 G1~G8이 모두 `map` 좌표계를 쓴다. 긴 팔 사이의 이동은 중앙 통로를 경유한다. 안내 데스크와 키오스크를 벽체·충돌 모델과 지도에 함께 반영했다.

| 파일 | 역할 |
|---|---|
| [SDF 월드](assets/airport.sdf.xacro) | Gazebo 벽·장애물, 물리·센서 플러그인 |
| [PGM 지도](assets/airport.pgm) · [지도 설정](assets/airport.yaml) | SDF와 같은 좌표·형상의 0.05 m 점유 격자 |
| [Waypoint](assets/waypoints.yaml) | A와 C가 사용하는 작업 지점 ID, D가 읽는 x·y·yaw |
| [실행 파일](airport.launch.py) | Jazzy 패키지의 TurtleBot3 Waffle과 Nav2 재사용 |
| [검증 스크립트](verify_airport.py) · [비용 비교](compare_orders.py) | AMCL·센서·TF 확인, 방향별 계획 경로, DDS 미션 검증, FIFO 비교 |

공항 SIM은 20 m LiDAR 범위와 모의 바퀴 주행 특성에 맞춘 AMCL 설정을 사용한다. Jazzy 기본 GridBased NavFn Dijkstra, MPPI, 로봇 반경과 costmap을 사용하며 정차 허용 반경은 0.15 m로 설정했다. 거리 검증은 별도 Gazebo 월드 좌표를 기록하고, 이를 위치 추정이나 주행 제어 입력으로 전달하지 않는다. SIM의 AMCL 설정과 Pose를 강의실 또는 실차로 복사하지 않는다.

## 1. 공통 준비

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `nav2_bringup`, `nav2_minimal_tb3_sim`, `ros_gz_sim`, `ros_gz_bridge`, `xacro`가 필요하다. 워크스페이스가 처음이면 다음 명령을 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && rosdep check --from-paths src --ignore-src && colcon build --symlink-install)
```

같은 Linux 환경에서 실행 중인 `run_case.py`가 ROS 도메인 또는 Gazebo 파티션을 이미 쓰고 있으면 다른 회차는 결과 폴더를 만들기 전에 종료한다. 각각 다른 값이면 병렬 실행이 가능하다. 이 검사는 이 실행기로 시작한 회차끼리 적용되므로, 수동으로 켜 둔 Nav2가 있다면 별도의 도메인을 선택한다.

첫 목표 송신 직후 또는 주행 중에 `acknowledge goal request for compute_path_to_pose`가 뜨면 `*.launch.log`의 bt_navigator 경고와 `*.d.log`의 같은 회차 송신·종료를 함께 확인한다. 첫 FollowPath가 시작된 뒤에도 같은 주행 UUID의 다음 경로 계산 요청에서 이 경고가 발생할 수 있다. 공항 SIM의 기본 NavigateToPose 트리에서는 ComputePathToPose와 FollowPath의 목표 수락 응답을 각각 최대 100ms 기다린다. Jazzy는 같은 포트를 해당 액션의 취소 요청 응답 대기에도 사용한다. 경로 계산·주행 완료 마감과 재출발 승인 규칙은 기존 설정을 따른다. G1·S2의 제어기 수락 경고와 S1의 통제 실험 결과는 [FollowPath 지연 및 실패 후 이동 관측](results/README.md#followpath-수락-지연과-실패-후-이동)에 있다. Nav2 프로필에서 별도 BT XML을 명시하면 지정한 파일을 그대로 사용한다.

S1로 움직이기 시작한 뒤 발생한 경우에는 경고 문구만으로 서버와 클라이언트 중 지연된 쪽을 특정할 수 없다. Jazzy의 `BtActionNode`는 ROS 시각으로 계산한 남은 시간이 이미 소진되면 해당 tick에서 응답을 읽기 전에 실패할 수 있다. 기본 SIM 동작 그대로 두 프로세스의 수락 응답을 계측하는 방법과 실제 대조 결과는 [S1 경로 요청 진단](diagnostics/planner_ack/README.md)에 있다.

시작 시 지도 서버, AMCL 순서로 lifecycle ACTIVE를 확인한다. 노드마다 제한 시간은 45초이며, 시간 초과 로그에 마지막으로 확인한 상태를 남긴다. 읽기 전용 GetState 응답이 10초 안에 오지 않으면 해당 요청을 제거하고 남은 시간 안에서 새로 조회한다. 시간이 소진되면 목표를 보내기 전에 종료한다. `failed to send response to /map_server/change_state`가 있으면 지도 읽기 로그와 상태 전환 응답을 함께 확인한다. Jazzy Fast DDS는 요청을 받은 뒤 응답 수신자와의 연결이 제한 시간 안에 확인되지 않으면 응답을 쓰기 전에 종료할 수 있다. 공항 SIM은 응답 유실을 재현한 map_server·controller_server·smoother_server·planner_server·waypoint_follower·velocity_smoother·collision_monitor의 change_state 응답 writer에 500ms를 허용한다(기본 100ms). 별도 DDS 프로필을 사용하거나 다른 미들웨어를 선택한 경우에는 운영자 설정을 따른다. 지도 서버가 INACTIVE에 머물면 출발을 보류하며 상태 전환 명령을 다시 보내지 않는다.

공항 SIM의 D 프로세스에서 `/dispatch_goal`을 접수하고도 응답 전송에 실패한 기록이 있어, 이 응답 writer에만 별도로 500ms를 허용한다. 기본 Fast DDS 환경에서만 적용하며 사용자 DDS 설정을 유지한다. A의 접수 확인 기한(5초)은 그대로다. 응답이 유실되면 목표를 다시 보내지 않고 복구 대기로 전환한다.

공항 실행기 `run_case.py`는 Nav2 준비 확인을 마친 회차마다 전용 종료 서비스를 사용한다. 미션 종료 또는 중단 시 Gazebo·TF·D·C가 살아 있는 동안 Nav2의 lifecycle 종료 응답을 기다린다. 충돌 감시 노드와 주행 제어기에서 각각 유일한 상태 서비스를 조회해 둘 다 FINALIZED인지 확인한 뒤 프로세스를 정리한다. 미확인이면 회차를 실패 처리한다. 두 노드의 종료 응답으로 로봇의 물리적 정지를 판정할 수는 없다. 응답은 결과 폴더의 `*.shutdown.log`에 남는다. 준비 확인 전에 중단된 회차는 자신이 시작한 프로세스만 정리한다. 정상 미션에서도 종료 서비스 실패나 launch의 프로세스 사망 기록이 있으면 회차는 실패다.

아래 준비는 새 터미널마다 저장소 루트에서 실행한다. 공항 실행기는 기본 도메인 0과 강의실 실차 도메인 3을 거절한다. 사용 중인 실차·다른 SIM의 도메인과 다른 번호를 선택한다. Jazzy에서는 LOCALHOST로 설정해도 ROS_STATIC_PEERS에 명시한 상대와 통신할 수 있다. 아래 명령은 이 터미널의 명시적 상대 목록을 비운다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID=113 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="moveit_airport_${ROS_DOMAIN_ID}"
airport="$PWD/experiments/airport_sim"
evidence="/tmp/moveit-airport-${ROS_DOMAIN_ID}"
mkdir -p "$evidence"
```

## 2. 월드 실행과 비용표 생성

터미널 1에서 Gazebo 서버와 Nav2를 띄운다. GUI가 있는 환경에서는 `headless:=False use_rviz:=True`로 화면을 열 수 있다.

```bash
ros2 launch "$airport/airport.launch.py"
```

터미널 2에서 시뮬레이션 시계, 스캔, Odometry, HOME의 AMCL과 map→base_link TF, Nav2 ACTIVE를 확인한다. 이어서 같은 플래너에서 방향별 13×12개를 계산한다. 로봇은 HOME에서 대기하므로 이 단계는 계획 경로를 측정한다.

```bash
python3 "$airport/verify_airport.py" init
python3 "$airport/verify_airport.py" costs "$evidence/cost_snapshot.json"
python3 "$airport/compare_orders.py" "$evidence/cost_snapshot.json" | tee "$evidence/plan_comparison.json"
```

스냅샷은 `route_optimizer`가 읽으며 `cost_snapshot.recordings.json`에는 Nav2가 반환한 XY 경로를 저장한다. 같은 기록에서 비용 버전을 다시 만들려면 `python3 -m route_optimizer.cost_snapshot "$evidence/cost_snapshot.recordings.json"`를 실행한다. 다른 Gazebo/Nav2 빌드나 라이브 Costmap 입력으로 다시 수집하면 비용과 버전이 달라질 수 있으므로, 비교에서는 한 스냅샷을 고정한다.

## 3. 수거·인계·전달·HOME 복귀 시험

터미널 2에서 확인이 끝난 뒤 C를 띄운다. 별도 터미널 3에서 D를 시작한다. 터미널 4에서 주문을 실행한다. 각각 위의 공통 준비를 먼저 실행한다.

```bash
# 터미널 2 · C
ros2 run route_optimizer route_optimizer --ros-args \
  -p cost_snapshot_path:="$evidence/cost_snapshot.json"

# 터미널 3 · D
python3 -m amr_navigation.gate1_mock d --ros-args \
  -p use_sim_time:=true -p wait_for_nav2_before_dispatch:=true \
  -p waypoints_file:="$airport/assets/waypoints.yaml" 2>&1 | tee "$evidence/d.log"

# 터미널 4 · A와 인계 주입
python3 "$airport/verify_airport.py" mission single "$evidence/cost_snapshot.json" "$evidence/single.json"
```

- `single`은 S4에서 수거해 G8에서 인계한 뒤 HOME에 복귀한다.
- `multi`는 S1→G5, S3→G1, S2→G6, S4→G8로 시작한다. 첫 전달 목표가 Nav2에서 실행 중이고 해당 구간에서 0.50 m 이상 움직인 후 S2→G7을 등록한다. 첫 전달 인계가 끝나기 전에 기존 UUID·단계·계획 버전이 유지되는지 확인하고, 인계 후에만 다음 계획을 적용한다.
- 각 시험 전 Gazebo·Nav2와 D를 새로 시작해 HOME 및 목표 이력을 초기화한다. 파일 메타데이터와 설정이 같으면 기존 비용표를 재사용할 수 있다. 한 도메인에서 두 시험을 동시에 실행하지 않는다.
- 실제 (C) OptimizeRoute, D의 기존 어댑터와 Gazebo Nav2를 DDS로 사용한다. 웹 대신 A의 인계 호출 경계로 확인 이벤트를 주입한다. A는 Nav2의 UUID별 SUCCEEDED와 인계 대기 상태를 각각 확인하며, HOME 복귀는 별도 목표로 검증한다. 옆의 `d.log`에서 `[SEND]`와 `[RESULT]`의 각 UUID가 한 번인지 대조한다.
- `compare_orders.py`의 거리는 고정 비용표로 계산한 **계획 경로**다. `mission`의 주행 거리는 Gazebo가 내보내는 모형의 월드 좌표를 시간순으로 기록한 뒤 연속한 두 점 사이의 평면 거리를 더한 값이다. 계측 대상은 **SIM 로봇**이다. 부하, 하역 시간, 반복 성공률 및 실차 거리는 별도 조건에서 측정한다.
- 초기 4건 최적화는 부분적으로 두 가방 이상을 동시에 적재하는 방문 순서를 만들 수 있다. 다중 SIM은 최대 4개의 가상 가방을 사용한다. 초기 계획과 신규 후보는 현재 적재 상태에서 남은 순서를 재생해 상한을 검사한 뒤 주행한다. 가방 한 개 시나리오는 아래의 전용 실행기로 별도 검증한다. 강의실 시험의 주문은 현장 지도와 비용표를 확인한 뒤 확정한다.

## 4. 지도 수정과 재검증

지도 변경이 필요한 경우 `make_airport.py`의 통로·장애물과 Waypoint YAML을 함께 확인한다. Ubuntu의 `python3-pil` 및 `python3-yaml`이 필요하다.

```bash
python3 "$airport/make_airport.py"
python3 -m pytest -q "$airport"
xacro "$airport/assets/airport.sdf.xacro" -o "$evidence/airport.sdf"
gz sdf -k "$evidence/airport.sdf"
```

지도·Waypoint·플래너·Costmap 중 하나라도 바뀌면 방향별 비용을 다시 측정한다. 기존 공식 TurtleBot3 샌드박스 및 강의실 구성은 각자의 경로에서 따로 실행한다.


## 5. 접수 순서와 최적화 순서의 실제 주행 비교

공통 준비를 마친 뒤 각각 새로운 HOME에서 한 번씩 실행한다. 두 실행은 동일한 지점, 방향별 비용표, 주행 설정과 인계 조건을 사용한다. 출력은 새 디렉터리를 지정한다. 첫 실행이 생성한 비용표를 두 번째 실행이 그대로 읽는다. 저장된 비용표는 Gazebo 기동 전에 버전 해시, 전체 방향의 도달 가능 여부, 지도·좌표·주행 설정을 확인한다. 같은 폴더에 비용표가 없으면 한 실행기만 생성할 수 있다. 생성이 끝난 뒤에는 서로 다른 도메인·파티션의 실행기들이 같은 표를 읽을 수 있다.

```bash
python3 "$airport/run_case.py" optimized "$evidence"
python3 "$airport/run_case.py" fifo "$evidence"
python3 "$airport/report_runs.py" "$evidence" > "$evidence/comparison.json"
```

접수 순서는 실험용 서비스가 주문 번호순으로 수거·전달을 한 건씩 수행하도록 답한다. 최적화는 실제 C 서비스를 사용한다. 두 경우 모두 A가 계획을 검증하고 D가 Gazebo의 Nav2에 목표를 보낸다. 다섯 번째 주문은 양쪽 모두 첫 전달을 수행하는 중에 들어온다. 인계 확인은 A의 호출 경계에서 주입한다. 사람이 웹으로 인계하거나 물품의 무게가 주행에 미치는 영향은 별도 검증 대상이다.

계획값은 실제로 승인된 구간의 방향별 Nav2 비용 합계다. 주행값은 `*.trajectory.csv`에 기록하는 Gazebo 월드 좌표의 이동 거리 합계다. 각 인계 경계에서 로봇이 정차한 뒤 좌표를 확인하며, 출발 시 적재량이 0인 구간만 공차에 포함한다. 첫 구간의 시작 표본이 HOME에서 0.25 m 이내인지 대조하며, HOME 출발과 최종 복귀도 거리에 포함한다. 샘플 간격이 0.25초를 넘거나 도착 시 월드 위치 오차가 0.40 m를 넘으면 실행을 실패로 기록한다. 비교 보고서는 원본 궤적 및 비용표로 구간 거리를 독립적으로 재계산하고, 실제 UUID별 송신·도착, 10회 인계, 적재 상한, 재계획 적용 및 HOME 복귀를 대조한다.

`run_case.py`는 각 주행이 끝나면 미션 기록, 원본 궤적, D 로그와 비용표를 대조해 `<정책>.audit.json`을 저장한다. `replan_handoff`에는 첫 전달 지점과 A에서 인계 호출 직전·직후 읽은 계획 버전이 들어간다. 이 시나리오에서는 첫 전달 인계에서만 1에서 2로 바뀌며, HOME에서는 인계 없이 종료한다. 두 칸 시험은 각 인계 후 어느 칸에 어느 주문의 가방이 남았는지도 대조한다.

Gazebo를 다시 띄우지 않고 한 번의 주행을 재검사하려면 빌드한 ROS 작업공간을 source한 뒤 아래 명령을 실행한다. 정책은 `optimized`, `fifo`, `one-bag`, `two-slots` 중 고른다.

```bash
python3 "$airport/report_runs.py" "$evidence" --policy optimized
```

기존 배포 기록에는 인계 직전·직후 버전이 없다. 위 단일 주행 검사는 해당 증거가 빠지면 실패한다. 과거 두 정책의 거리 비교는 §5의 `--policy` 없는 명령으로 재현할 수 있다.

## 6. 가방 한 개로 주문 세 건 재현

위의 공통 준비(ROS 2 Jazzy 빌드, 별도 ROS 도메인·Gazebo 파티션, `LOCALHOST`)를 먼저 적용한다. 저장소 루트에서 새 출력 폴더를 지정하고 보관된 비용표를 풀어 다음을 실행한다.

```bash
evidence="$(mktemp -d)"
unzip -p experiments/airport_sim/results/measurement_inputs.zip cost_snapshot.json \
  > "$evidence/cost_snapshot.json"
python3 experiments/airport_sim/run_case.py one-bag "$evidence"
```

실행기는 새 HOME에서 Gazebo·Nav2를 시작하고 AMCL 초기화, 센서와 TF 수신, Nav2 활성 상태를 확인한다. 비용표와 지도·Waypoint·Nav2 설정도 대조한다. 설치 환경의 Nav2 설정이 달라 비용표 검증이 실패하면 **새 빈 출력 폴더**에서 압축 해제 없이 실행해 비용표를 다시 측정한다. 비용표가 바뀌면 남은 주문의 방문 순서가 달라질 수 있다.

A와 C는 모두 `max_payload_bags=1`로 동작한다. 초기 주문은 S1→G2와 S1→G1이다. 첫 전달 목표로 0.5m 이상 주행했고 Nav2에서 해당 목표가 실행 중일 때 S2→G1을 추가한다. 인계 이벤트는 시험 코드가 A에 입력한다.

- G2 도착과 하역 인계 전까지 기존 목표 UUID와 계획 v1이 유지돼야 한다. G2 인계 후 계획 v2를 적용한다.
- 수거·전달 인계 6회를 거치며 적재량은 항상 1개 이하다. Nav2 목표 7개는 각각 고유한 UUID로 1회 송신·성공하고 마지막 목표는 HOME이다.
- `one-bag.json`과 `one-bag.trajectory.csv`에 미션과 궤적이 기록된다. 실행기는 이를 D 로그와 대조한 뒤 `one-bag.audit.json`을 생성한다. 실패 시 같은 폴더의 초기화·주행 로그를 확인한다. 다시 실행할 때는 새 폴더를 사용한다.

이 절차는 Gazebo SIM과 실제 ROS 2 서비스의 통합 검증이다. 웹 인계와 강의실 실차 주행은 별도 검증으로 진행한다.

## 7. 두 칸의 감지 상태와 작업자 인계 분리

§6과 같은 격리 환경에서 다음을 실행한다. A와 C의 동시 적재 상한은 2이며, A에서만 `monitor_bag_slots:=true`를 사용한다.

```bash
evidence="$(mktemp -d)"
unzip -p experiments/airport_sim/results/measurement_inputs.zip cost_snapshot.json \
  > "$evidence/cost_snapshot.json"
python3 experiments/airport_sim/run_case.py two-slots "$evidence"
cat "$evidence/two-slots.audit.json"
```

초기 주문 S4→G8, S3→G7을 등록하고 첫 전달 주행 중 S4→G6을 추가한다. 가상 적재함 두 칸이 동시에 차는 구간이 있어야 한다. 각 도착에서 실행기가 독립적으로 관리하는 가상 가방 위치와 A의 지정 칸을 대조하고, 감지 신호 변경 후에도 인계 대기 상태인지 검사한 뒤 작업자 확인을 주입한다. 인계 6건, 첫 전달 인계 후 재계획 적용, HOME 포함 서로 다른 UUID 7건의 송신과 성공, 궤적과 비용표를 검증한다. 슬롯 기록은 `two-slots.json`의 각 인계 구간에서 `slot`, `slots_after`로 확인한다.

Gazebo와 Nav2에서 실제로 시뮬레이션하는 부분은 주행이다. 적외선 광학, 실물 가방, GPIO, 직접 누르는 웹 화면, 물리적 정지는 이 실행 범위에 포함되지 않는다.

## 8. 가방 이탈과 목표 취소

Jazzy와 빌드한 워크스페이스를 source한 뒤 저장소 루트에서 실행한다. 실차와 분리된 빈 도메인에서만 사용한다.

```bash
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID=106 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=moveit_slot_stop_106
evidence="$(mktemp -d)"
unzip -p experiments/airport_sim/results/measurement_inputs.zip cost_snapshot.json > "$evidence/cost_snapshot.json"
plugin_build="$(mktemp -d)"
cmake -S experiments/airport_sim/owned_follow -B "$plugin_build"
cmake --build "$plugin_build"
python3 experiments/airport_sim/run_case.py slot-stop "$evidence" \
    --owned-follow-plugin "$plugin_build/libmoveit_sim_identity.so"
python3 experiments/airport_sim/report_runs.py "$evidence" --policy slot-stop
```

이 정지·재출발 시험에는 #35의 D 디스패처와 #36의 공항 SIM 실행기가 함께 필요하다. 일반 D는 상위 목표의 CANCELED나 ABORTED 응답만 받으면 UNKNOWN을 유지한다. 위 옵션은 해당 실행이 띄우는 Gazebo 환경에서만 공항 기본 트리의 FollowPath·Spin·BackUp 발행 전에 액션 종류와 하위 UUID를 상위 UUID별로 기록한다. 기존 플러그인을 사용했다면 위 명령으로 다시 빌드한다. 취소 신호를 받으면 추가 발행을 닫고 상위 목표 취소를 요청한다. 이미 송신 중인 하위 목표가 있으면 잠금이 해제된 다음 해당 부모의 하위 UUID를 확정한다. 그동안 재출발은 보류하며, 확인된 자기 하위 목표에만 취소를 요청한다. 하위 상태가 계속 ACCEPTED 또는 EXECUTING이면 같은 UUID의 취소를 1초 이상 간격으로 재요청한다. 취소 응답으로 정지를 확정하지 않는다. 하위 상태를 확인할 수 없거나 다른 활성 목표가 있으면 재출발을 보류한다. 하위 종료 뒤 월드 위치가 2초 이상 안정적이고, 마지막 표본과 수신이 모두 0.25초 이내여야 정지를 인정한다. 월드 위치는 world → base_footprint 프레임으로 수집한다. /airport/world_odom 발행자가 공항의 airport_pose_observer 하나일 때만 정지 표본을 쌓으며, 프레임이나 발행자 구성이 달라지면 관측을 처음부터 다시 한다. 정지 증거는 조회와 다음 송신 시점에 다시 검사한다. 공항 설정의 FollowPath 및 spin·backup·drive_on_heading·assisted_teleop 상태도 확인한다. 관측된 활성 보조 주행 명령이 있으면 보류하며, 그 명령의 취소는 발행자 책임이다. 재승인에 이미 사용한 이전 UUID를 다시 조회하면 UNKNOWN을 반환한다. 새 G8 요청을 송신할 때 D는 `follow-ownership/<새 UUID>/release.json`에 그 판단에 사용한 이전 UUID, 하위 목표별 종료 상태, 위치·방향 표본과 확인 시각을 기록한다. 시험 실행기는 별도로 `slot-stop.actions.csv`의 목표 상태 변화와 전체 월드 궤적을 수집한다. 사후 검사에서는 송신자 기록·종료 상태·재승인 시점·전체 관측 표본까지 일치해야 `stop_release` 결과를 남긴다. 실행마다 새 결과 디렉터리를 사용하며 부모별 기록과 적용한 트리는 그 안의 `follow-ownership/`에 남는다.

S4 인계 후 G8로 0.5m 이상 이동하면 가상 1번 칸의 감지가 사라진다. A의 실험용 콜백이 /airport_sim/stop_bag_goal에 해당 UUID를 보내고, D 실험 래퍼는 일치하는 활성 목표만 한 번 취소한다. 취소 요청 자체는 정지 증거가 아니다. Nav2 CANCELED, D의 NO_ACTIVE_GOAL과 지연 송신 없음, Gazebo 위치를 함께 검사한다. 2초 안정화 뒤 가방 신호를 복구하고 다음 2초 동안 최대 위치 변화가 2cm 미만이고 최초 방향에서의 최대 회전각이 1도 미만이어야 한다. 1도는 공항 SIM의 정지 판정 기준이다. 새 회차는 월드 좌표와 함께 방향(yaw, rad)을 기록하고, 과거 위치 전용 CSV는 방향 검증에서 제외한다. 이 구간에서 시간이 역행하거나 같은 시각이 반복되거나 월드 좌표 간격이 0.25초를 넘으면 정지를 확인할 수 없어 시험을 실패 처리한다. 관측 시간, 표본 수, 최대 간격과 최대 변위는 결과 JSON의 `stationary_window`에서 확인한다. 이 값은 제동 거리가 아니다.

가방 미복구 또는 승인 누락 시 재시도는 금지한다. 실행기가 작업자 승인을 모의한 뒤 새 시도와 새 UUID로 G8을 다시 요청한다. S4·G8·HOME 도착 오차는 각각 0.40m 이내여야 하며, 인계 2회, D 송신 순서 S4 → G8(취소) → G8 → HOME, 추가 송신 없음을 대조한다. 재검사는 D 로그에서 첫 G8 목표의 취소 요청과 CANCELED 결과가 모두 새 G8 UUID 송신보다 앞서는지 대조한다. S4, 재출발한 G8, HOME은 각각 한 번 SUCCEEDED여야 한다. 정지 관측 구간의 Gazebo 원본 시각·좌표는 `slot-stop.stationary.csv`에 저장한다. 재검사는 그 좌표에서 표본 수·관측 시간·최대 간격·최대 변위를 다시 계산해 결과 JSON과 대조한다. 해당 CSV가 없는 기존 회차는 정지 변위를 사후 재검증할 수 없다. 새 회차는 미션과 종료 검사가 모두 성공한 뒤 독립 대조 결과를 `slot-stop.audit.json`에 저장한다.

`slot-stop`과 `one-bag-stop`의 미션 검증 중 예외가 발생하면 검증기가 그때까지 받은 좌표와 액션 상태 변화를 각각 `*.failed.trajectory.csv`, `*.failed.actions.csv`에 남긴다. 자료가 없는 항목은 생성하지 않는다. 좌표는 S4 접근 전부터 포함하며, 하위 액션은 소유권 플러그인을 사용한 회차에서만 수집한다. 검증기가 종료된 뒤에 일어난 취소나 정지는 이 파일로 확인할 수 없다. 성공 회차 대조에는 사용하지 않는다.

기본 D 노드와 일반 웹 실행에는 이 취소 경로를 연결하지 않는다. 취소 요청 유실, D 장애, 실물 센서와 하드웨어 비상 정지는 실차 안전 검증 대상이다.

가방 이탈 회차는 S4 도착부터 HOME 도착까지 Gazebo 좌표를 `slot-stop.trajectory.csv`에 남긴다. 재검사는 같은 비용 버전의 S4·G8·HOME 좌표로 각 도착 오차(최대 0.40m)를 다시 계산하고, 정지 관측 CSV가 전체 궤적의 같은 시각과 위치인지 대조한다. `loss_to_window_start_m`은 가상 이탈 입력 직전 마지막 위치 표본부터 정지 관측 시작까지 연속 표본 사이의 거리를 합산한 값이다. 관측 구간의 길이(초)는 `loss_to_window_start_s`에 남긴다. 실물 센서 지연이나 실차 제동 거리는 이 값으로 산정할 수 없다. 과거 자료에 전체 궤적과 시각이 모두 없으면 도착 오차의 기록 범위만 검사해 `arrival_check: summary_only`로 표시한다. 새 회차의 성공 파일에는 `world_trajectory` 대조가 필요하다.

D의 시뮬레이션 시계 입력만 끊긴 경우에도 이미 보낸 하위 주행 목표의 취소는 단조 시계로 재시도한다. 정지 증거의 신선도에는 여전히 시뮬레이션 시각이 필요하다. S4의 하위 수락 응답을 250ms 늦춘 Gazebo 회차에서 상위 목표 종료 후 같은 3.996초 동안 누적 이동 거리는 수정 전 1.835m, 수정 후 0.193m였다. 두 회차 모두 109회 조회가 보류되었다. 이 값은 해당 실험에서 관측한 이동량이다.

상위 목표가 종료되고 하위 목표가 모두 종결된 뒤, D가 처음으로 관측 조건을 만족한 SIM 시각부터 2초 이상 연속된 Gazebo 위치·방향 표본을 모은다. 콜백이 늦게 도착해도 그 기준보다 오래된 표본은 제외한다. `release.json`의 `not_before_sim_ns`로 시작 시각을 재검사할 수 있다. 이전 아카이브는 별도 구독자가 기록한 상태 전이·궤적으로 검사한다.

종료 명령 응답이 20초 동안 오지 않으면 실행기는 해당 회차를 실패로 남기고, 같은 명령을 반복하지 않는다. 이때 `*.shutdown.log`에는 collision_monitor·controller_server의 개별 상태를 함께 남긴다. Gazebo 점검에서 관리자가 실행한 뒤 응답만 유실시킨 경우 두 노드는 모두 finalized였고, 명령을 관리자가 처리하기 전에 차단한 경우에는 둘 다 active였다. 두 노드의 상태는 명령 처리 단계를 진단하기 위한 자료다. 정상 종료 판정에는 관리자의 성공 응답도 필요하다.

### 가방 1개 상한으로 두 칸 감시

위 환경 변수와 비용표를 유지하고 새 로그 경로에서 실행한다.

```bash
single="$(mktemp -d)"
cp "$evidence/cost_snapshot.json" "$single/"
python3 experiments/airport_sim/run_case.py one-bag-stop "$single" --owned-follow-plugin "$plugin_build/libmoveit_sim_identity.so"
python3 experiments/airport_sim/report_runs.py "$single" --policy one-bag-stop
```

A와 C 모두 가방 1개로 제한한다. 두 칸을 모두 관측하고 1번 칸만 사용한다. 최초 준비 상태 미확인 시 선점이 거절되는지 먼저 검사한다. 이후 실험 코드가 장치와 주행 준비 신호를 모의로 공급하고 위와 같은 취소·복구 절차를 확인한다. 실제 C·D 준비 상태를 판정하거나 실차 구동을 허용하는 설정은 아니다.

## 9. 하역 지연 알림과 이동 중·도착 후 서버 재시작

§1의 로컬 전용 ROS 도메인과 고유 Gazebo 파티션을 사용한다. ROS 패키지와
`aiohttp`를 함께 불러올 수 있는 Python 환경이 필요하다.

```bash
evidence="$(mktemp -d)"
unzip -p experiments/airport_sim/results/measurement_inputs.zip cost_snapshot.json > "$evidence/cost_snapshot.json"
python3 experiments/airport_sim/run_case.py unload-recovery "$evidence"
```

[검증기](verify_unloading.py)가 공항 SIM에서 가상 적재함 두 칸을 발행하고
A의 로컬 HTTP 서버로 S4 수거와 G8 전달을 요청한다. S4에서 0.5m 넘게 떨어지고
G8 목표가 실행 중일 때 A만 재시작해 새 실행 요청이 409로 거절되는지 본다.
기존 Nav2 목표는 계속 움직일 수 있다. A 재시작은 제동이 아니다.
기존 목표 UUID가 성공하고 도착 조회로 인계를 복원한 뒤 다시 승인한다.
G8에서 1번 칸에 짐을
남겨 서버의 단조 시계 기준 30초·60초 알림을 관찰한다. A만 종료 후 같은
임시 DB로 재시작한다. 기존 목표의 도착을 다시 확인하고 재승인 전 인계가
409로 거절되는지, 재승인 후 30초 알림 ID가 유지되는지 확인한다. 짐을
꺼내고 같은 인계 ID를 두 번 보내도 전체 수락 기록은 수거·전달 각각 1건이어야 한다.

정상 종료 후 D 로그의 S4·G8·HOME 송신과 성공이 서로 다른 목표 UUID로
각각 한 번이어야 통과한다. `unload-recovery.json`에 Gazebo 도착 위치 오차와
G8 재승인 후 최초 알림을 읽기까지의 실제 경과 초를 남긴다. 임시 DB는
시험 종료 시 삭제한다. 실제 하드웨어, E 화면과 알림음은 이 시험 범위 밖이다.

같은 조건에서 A가 예고 없이 종료될 때를 확인하려면 새 증거 폴더에 같은
비용표를 준비하고 위 명령의 `unload-recovery`를 `unload-crash`로 바꾼다.
시험기가 직접 띄운 임시 A 프로세스만 두 시점에 강제 종료하고 매번
종료 원인이 SIGKILL인지 검사한다. 마지막 A는 정상 종료한다.
`unload-crash.json`의 `restart_mode`가 `crash`일 때만 이 시험의 근거로 인정한다.
전원 손실이나 D·Nav2 동시 중단은 재현하지 않는다.
