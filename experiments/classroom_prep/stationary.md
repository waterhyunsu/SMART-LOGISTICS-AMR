# C·D 정지 점검과 지도 준비

공용 PC와 Waffle Pi가 준비되면 C와 D가 함께 확인한다. 장비가 없으면 [점검표](stationary.csv)에 미확인 사유와 다음 점검 시점을 적고 D의 오프라인 지도 확인을 진행한다.

## 시작 조건

- 작업자가 기체를 고정하고 구동을 차단한다. 정지 수단의 위치와 접근 가능 여부를 확인한다. 실제 제동 성능은 후속 현장 시험 항목이다.
- 기존 Bringup이 준비된 상태에서 확인한다. 자율주행, 원격 조작, SIM, 기록 재생과 섞지 않는다. 모르는 발행자가 보이면 C와 D가 먼저 확인한다. AI가 기체에 접속하거나 제어 노드를 실행하지 않는다.
- PC와 로봇의 시각, Jazzy 환경, 도메인과 탐색 설정을 비교한다. 지난 관측은 [기체 기록](../../docs/TURTLEBOT3_BRINGUP.md)에서 확인한다. 해당 환경의 현재 값은 새로 확인한다.

## C · 두 장치에서 비교

작업자가 각각의 ROS 환경이 적용된 터미널에서 실행한다. 이 명령들은 환경과 토픽을 읽는다. 공용 PC와 로봇에서 각각 확인한 결과를 따로 기록한다.

```bash
printf '%s\n' "$ROS_DISTRO" "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "$ROS_AUTOMATIC_DISCOVERY_RANGE"
date -u
ros2 node list
ros2 topic list -t
ros2 topic info /clock --verbose
ros2 topic info /cmd_vel --verbose
ros2 topic info /scan --verbose
ros2 topic info /odom --verbose
timeout 8s ros2 topic echo /scan --once --field header --qos-reliability best_effort
timeout 8s ros2 topic echo /odom --once
```

빈 환경 변수는 기본값일 수 있다. 두 장치의 수신과 노드 목록을 함께 확인한다. 이전에 관측한 속도 타입은 `geometry_msgs/msg/TwistStamped`다. 발행자가 없으면 양쪽 타입 일치는 미확인이다. 실차 정지 점검에서 `/clock`이 없거나 구독자만 있을 수 있다. `/clock` 발행자가 한 개 이상이거나 `/cmd_vel` 발행자가 여럿인 경우, 또는 시각이 역전된 경우에는 상태를 기록하고 중단한다.

## D · 공용 PC의 TF와 지도 도구

```bash
ros2 topic info /tf --verbose
ros2 topic info /tf_static --verbose
timeout 8s ros2 topic echo /tf --once
timeout 8s ros2 topic echo /tf_static --once --qos-durability transient_local
timeout 8s ros2 run tf2_ros tf2_echo odom base_footprint
timeout 8s ros2 run tf2_ros tf2_echo base_footprint base_scan
ros2 pkg prefix turtlebot3_cartographer
ros2 pkg prefix nav2_map_server
ls -l "$HOME/maps/lidar_check.yaml" "$HOME/maps/lidar_check.pgm"
```

`tf2_echo`는 계속 실행되므로 8초 뒤 종료될 수 있다. 유효한 변환이 출력됐는지 본다. 프레임 이름은 실제 `/odom`의 부모·자식과 `/scan` 헤더에 맞춰 대조한다. 토픽 존재만으로 변환 성공으로 판단하지 않는다. 정식 매핑 전 `map → odom`이 없을 수 있다. 과거 확인용 파일이 없다면 그대로 기록한다.

## 정지 관측 결과

C가 장비 상태와 통신 범위를 확인한 뒤에만 [A 정지 점검표 1절](../../ros2_ws/src/mission_manager/REAL_PREFLIGHT.md)의 상판 장착 전 관측을 선택해 진행한다. 모의 입력은 실차 점검과 별도로 둔다. 지금은 `--baseline`과 `--expect`를 사용하지 않는다.

| 항목 | 해석 |
|---|---|
| `mode`, `domain`, `laser_frames` | 실제 확인한 도메인과 레이저 프레임을 대조한다. |
| `signals_present`, `stationary` | 둘 중 하나라도 거짓이면 해당 관측을 다시 확인한다. |
| `cmd_vel_publisher_count` | 같은 타입도 별도로 센다. 발행자가 있으면 먼저 출처를 확인한다. |
| `cmd_vel_type_mismatch` | 참이거나 정지 관측 명령의 종료 코드가 0이 아니면 원인을 확인하고 다시 점검한다. |
| `slots` | 센서 미장착 상태의 두 `null`은 미수신이다. 빈 칸 판정에 쓰지 않는다. |
| `motion_authorized` | 항상 `false`다. 이 관측은 주행을 허가하지 않는다. |

D는 별도 지도 저장 폴더와 파일명만 정한다. 예를 들어 `classroom_YYYYMMDD_r01/`에 `map.yaml`, `map.pgm`, `waypoints.yaml`을 모은다. 정식 지도를 만들 때는 지도 YAML의 이미지 참조가 같은 폴더의 PGM을 가리키는지 확인한다. 실측 전 좌표는 [양식](map/waypoints.template.txt)의 `null`을 유지한다.
