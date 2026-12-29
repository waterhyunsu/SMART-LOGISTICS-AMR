# F75 한 구간용 정지 대기 RPP 후보

**[초안-팀합의필요] 격리 실험용, 현장 미배포.** `COLCON_IGNORE`로 공용 빌드에서 제외했다.
기존 런치와 Nav2 설정은 유지한다. 공용 설정 반영 전 D가 제어기 동작을, A·C가
#69의 승인과 독립 정지를 검토해야 한다.

`moveit_field::LockedRPP`는 Jazzy의 RegulatedPurePursuitController를 상속한다.
속도 발행자는 기존 ControllerServer다. 대기 중 매 호출에서 시각이 새로 찍힌
0 명령을 반환한다. 이전 속도를 보관하지 않는다. 정지 대기가 끝나면 해당 주기의
제어를 기존 RPP에 위임한다.

- 목표 전송 전에 두 발행자를 준비한다. `/bt_navigator`의
  `/navigate_to_pose/_action/status`에 실행 중인 목표 한 건이 있고, 그 상태에서
  첫 정지 반환을 거친 뒤에만 `/moveit_field_owner`의 `/moveit/zero_ack_goal`을 받는다.
  두 주제는 reliable·volatile로 구독해 과거 상태를 가져오지 않는다. 한 배열에
  과거 종료된 목표까지 여러 건이 있으면 잠기므로 새 구간은 이전 상태가 비어야 한다.
- `zero_ack_goal`은 #69가 로컬 승인 뒤 0 명령 쓰기와 모터 감시 갱신 응답을 확인한 직후
  한 번 보내는 `unique_identifier_msgs/msg/UUID` 제어 계산 개시 통지다. 모터 승인과
  보드 준비 판정은 #69가 따로 수행한다. 다음 읽기에서 해당 보드 준비 응답까지
  확인하기 전에는 #69가 비영 속도를 모터에 보내지 않는다. 같은 UUID이고 DDS 원본
  발행 시각이 첫 정지 반환 시점 이후이며 수신 시점에 180ms 미만이어야 한다.
  미래 시각은 거부한다. 양측 시계를 현장에서 별도로 확인한다.
- 양쪽 단일 발행자의 이름·타입과 최초 GID를 확인하고 수신 표본의 GID도 대조한다.
  이 검사는 DDS 발신자를 인증하지 않는다. 현장 승인과 모터 제어는 #69에 남는다.
  ROS 상태 수신만으로 모터 승인을 만들거나 독립 정지를 해제하지 않는다.
- 같은 목표의 경로 갱신은 기존 `setPlan`을 유지한다. 목표 변경, 계산 개시 통지 중복,
  발행자 변경·유실, 취소, 목표 종료, 제어 실패 또는 비활성화 이후에는 잠금을 유지한다.
  시간 경과로 풀리지 않는다. 다음 구간에는 제어기 인스턴스를 새로 로드하고
  별도 목표·보드 승인을 받아야 한다. 진행 검사와 시간 한도는 변경하지 않았다.

### HOME 전환

F75 도착·정지 및 예약 해제 뒤 첫 실행 주체가 종료되면 LDS와 오도메트리도 종료된다.
복귀에는 **제어기와 전역 비용지도의 플러그인 인스턴스를 모두 새로 만든다**.
비활성화 후 활성화만 하면 `ObservedObstacles`가 첫 라이다 발행자 ID를 계속 요구한다.
새 실행에서 현재 발행자 ID와 지도를 대조하고 오도메트리 초기화에 맞춰 정지 위치를
다시 확인한다. F75에서 새 HOME을 만들지 않는다. 주행 중 발행자 교체는 계속 거부한다.

## 별도 빌드와 메모리 검사

저장소 루트의 새 셸에서 실행한다. 이 검사는 ROS 노드를 만들지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
work=$(mktemp -d)
cmake -S experiments/nav2_guard_sim/locked_rpp -B "$work/build" \
  -DBUILD_TESTING=ON -DCMAKE_INSTALL_PREFIX="$work/install"
cmake --build "$work/build" --parallel 2
ctest --test-dir "$work/build" --output-on-failure
cmake --install "$work/build"
AMENT_PREFIX_PATH="$work/install:$AMENT_PREFIX_PATH" "$work/build/check_gate" --plugin
```

## 격리 확인 범위

UTM ARM64·Jazzy에서 메모리 검사와 pluginlib 로드를 확인했다.
추가로 전용 LOCALHOST 도메인 네 개에서 실제 ControllerServer와 가상 상태 발행자,
고정 좌표 변환, 0.75m 합성 경로로 확인했다. 출력은 시험 전용 주제로 분리했다.
정상 회차는 통지 전 서로 다른 시각의 0 명령 6개, 통지 후 전진 명령 8개(0.03m/s),
취소 상태 뒤 마지막 4개가 0이었다. 잘못된 발행 노드, 잘못된 목표 UUID,
같은 이름의 발행자 GID 교체 세 회차에서는 0을 유지했다. 이 수치는 제어기 출력이다.
#69 기체 연결, 양측 시계, 평활기·충돌 감시기와의 전체 연결, 실제 주행·제동은 [미확인]이다.

## 선택형 단일 스캔 점유 격자

기본값은 꺼짐이다. 별도 시험 빌드에서만 위 CMake 구성에
`-DMOVEIT_OBSERVED_GRID=ON`을 더한다. D 검토 전 공용 설정과 런치는 유지한다.
격리용 전역 비용지도에서 `obstacle_layer.plugin`을
`moveit_field::ObservedObstacles`로 지정한다. 고정 `map` 좌표계,
`track_unknown_space: true`, 절대 토픽의 단일 LaserScan 발행자가 필요하다.
같은 입력이 표시와 광선 지우기를 모두 담당하고 `inf_is_valid: false`,
`observation_persistence: 0.0`이어야 한다.

기본 ObstacleLayer의 계산과 결합을 유지한다. 같은 버퍼를 읽는 동안 별도 미확인
격자에도 Nav2의 광선 추적을 적용한다. 이번 광선이 지난 셀에서만 차체 영역
지우기와 팽창 전의 장애물 레이어를 읽는다. 자유는 0, 점유는 100, 그 밖은 −1이다.
`/global_costmap/global_costmap`이 `/moveit/observed_occupancy`에
`nav_msgs/msg/OccupancyGrid`를 reliable·volatile로 발행한다. 관측 cloud의
시각을 그대로 사용하고 같은 시각에는 최대 한 번 발행한다. 스캔보다 갱신이 느리면
중간 관측은 누락될 수 있다. 기체 측은 180ms 제한과 원본 스캔의 GID·시각을 계속
대조해야 한다. Nav2 관측 버퍼는 표본별 GID를 제공하지 않는다.

별도 LOCALHOST 도메인의 Jazzy PlannerServer와 고정 TF, 15Hz 비용지도,
90ms 간격의 합성 정지 스캔으로 확인했다. 출력 16건의 시각이 모두 원본과
일치했다. 360개 광선 중 절반을 무한대로 교체하자 미확인 셀이 5,096개에서
5,720개로 증가했다. 스캔 중단 후 대기 220ms에 이어 650ms 동안 일반 장애물
레이어는 6건, 새 격자는 0건이었다. 과거 표본 재전송, 미래 표본 재사용,
두 번째 발행자 추가에서도 새 격자가 나오지 않았다. 실측 지도 크기에서의 처리
지연과 실제 라이다 시야는 [미확인]이다.

## F75 전용 AMCL 갱신 실험

정지나 저속 주행 때도 새 스캔으로 필터를 갱신하도록 PC에서
[`f75_amcl_updates`](amcl_updates.py)를 선택적으로 사용한다. 기존 정지 진단의
900ms 요청 주기와 공용 Nav2 설정은 유지한다. D 검토 전 현장 미배포다.
활성 `/amcl`과 해당 서비스가 발견된 뒤 기존 단일 스레드 루프를 감싼다.
도우미에는 명령 발행자, 외부 입력, 승인 처리 기능이 없다.

```python
from experiments.nav2_guard_sim.locked_rpp.amcl_updates import f75_amcl_updates

with f75_amcl_updates(node):
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.001)
        # 기존 PC 관측 처리와 구간 종료 검사를 계속 수행한다.
```

`/request_nomotion_update`에 50ms마다 비동기 `std_srvs/srv/Empty` 요청을
최대 하나만 보낸다. 응답은 필터 갱신 요청의 처리만 뜻한다. 서비스 경로 이상이나
응답 대기 180ms 이상이면 예외로 중단한다. 원본 스캔을 복제하거나 시각을 조정하지
않는다. 기체 측에서는 실제 `/amcl_pose`의 시각과 출처를 스캔과 대조하고,
같은 시점의 오도메트리·위치 수렴·180ms 유효 조건을 별도로 검증한다.

UTM ARM64·Jazzy AMCL 1.3.14, LOCALHOST 도메인 101에서 합성 지도와
고정 TF, 약 10Hz의 정지 스캔으로 검사했다. `update_min_d=0.25`,
`update_min_a=0.2`, `resample_interval=1`을 유지했다. 요청이 없을 때는
12장 중 1장, 1Hz 대조군에서는 20장 중 2장에 위치가 발행됐다. 위 도우미로는
40장씩 세 회차에 걸쳐 120건 모두 원본 시각과 순서가 일치했다. 회차 내 최대
간격은 101.04ms, 수신 시 최대 나이는 25.40ms였다. 세 회차 모두 스캔 중단 후
650ms 관측 구간에서 추가 위치는 0건이었다. 별도 요청 중복·만료·종료 검사 2건도
통과했다. 반복 관측 중 분산이 0인 표본도 있었다. 실차의 입자 과집중, 위치
정확도, 처리 부하와 장시간 누락 여부는 [미확인]이다.
