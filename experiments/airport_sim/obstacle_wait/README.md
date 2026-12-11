# 전방 장애물 대기·재개 — 공항 SIM

공항에서 한 목적지로 이동 중 전방 통로가 막혔을 때의 Nav2 동작이다. 평상시에는 1 Hz로 경로를 갱신하며 우회 가능한 경로를 따라간다. 플래너가 경로를 찾지 못하거나 제어기가 진행할 수 없고 전방 LiDAR가 장애물을 관측하면 경로 추종을 중단하고 최대 4초(SIM 시간) 대기한다. 전방이 먼저 열리면 대기를 끝내고, 두 경우 모두 정지한 자리에서 같은 목표로 먼저 재계획한다.

경로가 계속 막혀 있고 전방 장애물과 후방 여유가 함께 확인될 때만 Nav2의 충돌 검사가 적용되는 `BackUp`을 요청한다. 목표당 최대 한 번, 0.06 m/s로 0.15 m다. 후진 중에도 후방을 다시 확인한다. 후방이 막히거나 확인할 수 없으면 후진을 건너뛰거나 중단한다. 이후 정지 상태에서 주기적으로 경로를 확인한다. 통로가 열리면 원래 `NavigateToPose` 목표로 복귀한다. 복구 트리는 새 주문이나 인계 단계를 생성하지 않는다.

이 프로필의 기준은 공항 Waffle의 `base_scan`이다. 전방 ±35°에서 0.95 m 미만을 장애물로 판정하고 후방 반원 전체에서 0.60 m 여유를 확인한다. 0.65초보다 오래된 관측, 잘못된 프레임, 후방의 누락·무효 거리값은 후진을 승인하지 않는다. 이 수치는 공항 SIM 설정이며 실차 제동거리나 보행자 인식 성능을 뜻하지 않는다.

## 재현

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic과 빌드한 프로젝트 ROS 워크스페이스가 필요하다. 저장소 루트에서 다음을 실행한다. 매 회차는 선택한 로컬 ROS 도메인과 Gazebo 파티션을 단독으로 사용하고, 새 결과 디렉터리에 로그와 좌표를 기록한다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
airport="$PWD/experiments/airport_sim"
build="$(mktemp -d)"
cmake -S "$airport/obstacle_wait" -B "$build" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$build"
ctest --test-dir "$build" --output-on-failure
export LD_LIBRARY_PATH="$build:${LD_LIBRARY_PATH}"
export PYTHONPATH="$airport:${PYTHONPATH}"
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID=113 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="moveit_airport_wait_${ROS_DOMAIN_ID}"
results="$(mktemp -d)"
for scenario in clear retreat hold cancel; do
    /usr/bin/python3 "$airport/obstacle_wait/trial.py" "$scenario" "$results/$scenario" || break
done
```

`trial_corridor:=true`는 HOME 근처에 시험용 벽을 월드와 정적 지도 양쪽에 추가한다. 로봇이 이동을 시작한 뒤 진행 방향 약 0.5 m 앞을 가로막는 차단벽은 Gazebo에만 생성한다. 목표는 벽 너머 (2, 0) m에 있다. 후방 차단 시험에서는 뒤에도 별도 장애물을 놓는다. 매 회차는 Nav2 목표 하나를 보내고 그 목표 핸들의 결과, 재계획·대기·후진 액션 상태와 Gazebo 월드 좌표를 함께 기록한다.

기존 공항 미션에서 사용하려면 `run_case.py`에 `--obstacle-wait-plugin "$build/libmoveit_airport_obstacle.so"`를 추가한다. 직접 공항 launch를 쓸 때는 `obstacle_wait:=true`로 선택한다. 기본 공항 프로필과 실차 launch는 기존 설정을 사용한다.

## 검증 결과

2026-12-11, Ubuntu 24.04 ARM64 / ROS 2 Jazzy / Gazebo Harmonic. 아래 거리는 Gazebo 월드 좌표, 시간은 SIM 시각이다.

| 상황 | 관측한 동작 | 최종 목표 오차 |
|---|---|---:|
| 전방이 먼저 열림 | 대기 시작 후 1.61초에 차단벽을 제거했다. 대기 액션이 취소되고 후진 0회로 원래 목표에 도착했다. | 0.105 m |
| 전방 폐쇄 지속, 후방 여유 | 4초 대기 후 정지 상태에서 재계획이 실패했다. 0.153 m 후진 1회 후에도 통로가 닫힌 동안 재계획이 다시 실패했고, 차단벽 제거 후 도착했다. | 0.119 m |
| 전·후방 모두 막힘 | 전방을 10.00초간 막아 둔 동안 후진 0회. 정지 관측 구간에서 평면 변위 0.025 m 미만, 방향 변화 0.05 rad 미만. 전방만 열고 같은 목표에 도착했다. | 0.127 m |
| 추가 검증 — 후진 중 목표 취소 | 상위 목표와 후진 액션 모두 CANCELED. 전방을 연 뒤 6.01초간 관측했고 재출발하지 않았다. | 해당 없음 |

[회차별 원본 좌표·목표 UUID·액션 상태와 Nav2 로그 발췌](sim-traces.zip). `trace.json`의 `poses`는 [SIM 시각, x(m), y(m), yaw(rad)], `events`는 [관측 시각, 액션 종류, 하위 UUID, ROS GoalStatus] 또는 차단벽 이벤트다. 정상 도착 허용 오차는 0.25 m다. 네 회차 모두 종료 시 충돌 감시기와 제어기의 FINALIZED 상태를 확인했다.

일부 회차에서 Nav2가 하위 액션을 중단할 때 결과 응답을 제때 받지 못했다는 로그가 있었다. 실제 종료 상태, 정지 중 월드 좌표와 이후 이동을 함께 확인했다. 동시 기동을 시도한 후방 차단 예비 회차 한 건은 AMCL 활성화 전에 중단됐으며, 위 표는 별도로 다시 기동해 완료한 결과다.

후방 데이터 누락·무효값은 스캔 판정 단위 테스트로 확인했다. SIM의 세 상황은 주행 액션 단위로 검증했으며, 추가 취소 시험은 상위 목표 취소가 들어온 시점부터 측정했다. 물리 비상정지 입력, 적재 센서부터의 전체 전달 경로, 실차 제동·재출발은 이 결과의 검증 범위 밖이다.
