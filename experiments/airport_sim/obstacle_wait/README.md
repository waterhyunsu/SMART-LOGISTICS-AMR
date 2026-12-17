# 전방 장애물 대기·재개 — 공항 SIM

공항에서 한 목적지로 이동 중 전방 통로가 막혔을 때의 Nav2 동작이다. 평상시에는 1 Hz로 경로를 갱신하며 우회 가능한 경로를 따라간다. 플래너가 경로를 찾지 못하거나 제어기가 진행할 수 없고 전방 LiDAR가 장애물을 관측하면 경로 추종을 중단하고 [SIM 시간으로 4초를 설정한 대기 동작](navigate.xml#L34)을 시작한다. 전방 차단이 해제됐다고 감지하면 대기를 일찍 끝낸다. 대기가 끝나면 정지한 자리에서 같은 목표로 먼저 재계획한다.

경로가 계속 막혀 있고 전방 장애물과 후방 여유가 함께 확인될 때만 Nav2의 충돌 검사가 적용되는 `BackUp`을 요청한다. 목표당 최대 한 번, 0.06 m/s로 0.15 m다. 후진 중에도 후방을 다시 확인한다. 후방이 막히거나 확인할 수 없으면 후진을 건너뛰거나 중단한다. 후진 한도를 사용한 뒤에도 같은 목표로 매번 정지하고 경로를 확인한다. 재차 막힌 횟수에는 상한을 두지 않으며, 장애물과 관계없는 탐색·제어 오류는 상위 목표에 실패로 전달한다. 통로가 열리면 원래 `NavigateToPose` 목표로 복귀한다. 복구 트리는 새 주문이나 인계 단계를 생성하지 않는다.

이 프로필의 기준은 공항 Waffle의 `base_scan`이다. 전방 ±35°에서 0.95 m 미만을 장애물로 판정하고 후방 반원 전체에서 0.60 m 여유를 확인한다. 0.65초보다 오래된 관측, 잘못된 프레임, 후방의 누락·무효 거리값은 후진을 승인하지 않는다. 이 수치는 공항 SIM 설정이며 실차 제동거리나 보행자 인식 성능을 뜻하지 않는다.

행동 서버는 후진 목표의 UUID, 송신자의 응답 수신, 실행 권한의 유효성(단조 시계 기준 최대 650 ms)을 확인한다. 승인된 목표가 ACCEPTED 또는 EXECUTING 상태일 때만 권한을 갱신한다. 취소 중에는 권한을 회수하며, 650 ms를 넘긴 갱신은 거부한다. 각 후진 명령 직전 같은 LiDAR 메시지에서 전방 차단과 후방 여유를 재검사한다. Nav2의 기본 충돌 예측도 적용한다. 요청 응답을 놓친 목표에는 후진 명령을 발행하지 않는다. 유효 권한 회수, 센서 조건 상실 또는 동작 중 Nav2 오류에는 정지 명령을 보낸다.

## 재현

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic과 빌드한 프로젝트 ROS 워크스페이스가 필요하다. 저장소 루트에서 다음을 실행한다. 매 회차는 선택한 로컬 ROS 도메인과 Gazebo 파티션을 단독으로 사용하고, 새 결과 디렉터리에 로그와 좌표를 기록한다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
airport="$PWD/experiments/airport_sim"
build="$(mktemp -d)"
cmake -S "$airport/obstacle_wait" -B "$build" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$build"
cmake --install "$build" --prefix "$build/install"
ctest --test-dir "$build" --output-on-failure
export AMENT_PREFIX_PATH="$build/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$build/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$airport:${PYTHONPATH}"
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID=113 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="moveit_airport_wait_${ROS_DOMAIN_ID}"
results="$(mktemp -d)"
for scenario in clear retreat hold cancel midrear repeated; do
    /usr/bin/python3 "$airport/obstacle_wait/trial.py" "$scenario" "$results/$scenario" || exit 1
done
/usr/bin/python3 "$airport/obstacle_wait/trial.py" delayed_ack "$results/delayed_ack" \
    --delay-probe "$build/libairport_test_delay_ack.so"
```

`trial_corridor:=true`는 HOME 근처에 시험용 벽을 월드와 정적 지도 양쪽에 추가한다. 로봇이 이동을 시작한 뒤 진행 방향 약 0.5 m 앞을 가로막는 차단벽은 Gazebo에만 생성한다. 목표는 벽 너머 (2, 0) m에 있다. 8회 반복 시험은 같은 통로의 (2.9, 0) m를 사용한다. 후방 차단 시험에서는 뒤에도 별도 장애물을 놓는다. 매 회차는 Nav2 목표 하나를 보내고 그 목표 핸들의 결과, 재계획·대기·후진 액션 상태와 Gazebo 월드 좌표를 함께 기록한다.

기존 공항 미션에서 사용하려면 `run_case.py`에 `--obstacle-wait-plugin "$build/install/lib/libmoveit_airport_obstacle.so"`를 추가한다. 직접 공항 launch를 쓸 때는 `obstacle_wait:=true`로 선택한다. 기본 공항 프로필과 실차 launch는 기존 설정을 사용한다.

ROS 노드를 만들지 않고 검사하려면 빌드 뒤 오프라인 CTest 세 개만 실행한다. 이 검사는 센서 판정, 후진 권한, 모의 응답에 따른 행동 트리 복구를 확인한다.

```bash
ctest --test-dir "$build" -R '^airport_(guard_offline|sector|repeated_recovery)$' --output-on-failure
```

## 검증 결과

2026-12-13, Ubuntu 24.04 ARM64 · ROS 2 Jazzy · Gazebo Harmonic. 각 행은 새 공항 월드에서 목표 한 개를 전송한 결과다. 거리는 Gazebo 월드 좌표에서 측정했으며 시간은 SIM 시각이다.

| 상황 | 관측한 동작 | 최종 목표 오차 |
|---|---|---:|
| 대기 중 전방 개방 | 1.60초에 개방. 대기 액션 취소, 후진 없이 재개 | 0.119 m |
| 전방 폐쇄 지속, 후방 여유 | 정지 재계획 실패 후 후진 1회, 개방 후 재개. 후진 성공 관측 시 0.155 m, 개방 전 최대 0.159 m | 0.103 m |
| 전·후방 폐쇄 | 10.00초간 전방을 막고 후진 0회, 전방 개방 후 재개 | 0.122 m |
| 후진 중 후방에 장애물 추가 | 차체가 25 mm 이상 후진한 뒤 후방을 차단. 총 후진 0.045 m, 중단 후 4초간 정지 관측 | 0.116 m |
| 후진 중 작업자 취소 | 상위 목표 취소. 통로 개방 뒤 6.00초 관측 중 재출발 없음 | 취소 |
| 후진 승인 응답 지연 | 실제 행동 서버의 승인 응답 250 ms 지연. 하위 목표 중단, 측정 후진 0.000 m, 통로 개방 후 재개 | 0.112 m |
| 같은 통로에서 8회 막힘 | 같은 목표에 도달하는 동안 8회 정지, 각 개방 뒤 재계획과 전진, 후진 0회 | 0.175 m |

[전방 폐쇄가 지속되고 후방에 여유가 있던 회차](sim-traces.zip)의 `retreat/trace.json`에서 대기 시작부터 완료 관측까지는 SIM 시간으로 4.095초였다. [후진 성공을 관측한 시점](trial.py#L204)은 19.446초다. 직전 좌표 표본(19.440초)부터 19.548초까지 월드 X가 4.05 mm 더 감소했다.

![일반 후진과 승인 지연 시 관측한 속도 명령과 차체 위치](backup-command-trace.png)

녹색 영역은 접근이 끝난 뒤부터 전방 개방 직전까지다. 점은 실제 수신한 속도 명령이고 선은 차체의 전후 위치다. 승인 지연 시험에서는 이 구간에 `/cmd_vel_nav`에서 메시지 0개, `/cmd_vel`에서 14개를 수신했으며 후진 명령은 모두 0건이었다. 두 토픽 모두 구간 앞뒤의 전진 명령을 수신했다. 정상 후진 대조군에서는 각각 음수 27건, 53건, 최저 −0.06 m/s를 관측했다.

두 선택형 플러그인을 함께 사용한 별도 적재 이탈 시험도 완료했다. S4 적재 후 첫 G8 목표를 취소하고 정지를 관측한 뒤, 작업자 재승인을 받아 같은 G8로 다시 출발했다. 인계 2회 및 HOME 복귀를 확인했다. 독립 정지 구간은 57표본·2.016초로 최대 변위와 회전량이 모두 0이었다. 이 구간은 정지 후의 관측이며 제동거리는 별도로 측정하지 않았다. 이 시험에는 전방 차단벽을 추가하지 않았다.

원본 묶음에는 상황별 목표 UUID, 액션 변경 시각, 월드 좌표, 실행 결과, Nav2 로그 발췌와 합동 시험의 액션 기록이 있다. `trace.json`의 `poses` 순서는 SIM 시각, X(m), Y(m), yaw(rad)다. 정상 도착 허용 오차는 0.25 m다. 일곱 주행 모두 정상 종료 과정에서 충돌 감시기와 제어기의 FINALIZED 상태를 확인했다. 일부 하위 액션 중지 시점에는 Nav2 응답 지연 경고가 남아 종료 상태와 실제 움직임을 함께 대조했다. [시험별 원본 기록](sim-traces.zip)

후방 센서 누락·노후, 실행 권한 소유 프로세스 종료 및 Nav2 오류 발생 시 정지 출력은 자동 테스트에서도 확인했다. 물리 비상정지 버튼, 실물 센서, 실차 제동거리·재출발은 현장 검증 항목이다.
