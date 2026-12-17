# MOVEIT 강의실 정지 점검표

지도 없이 상판과 센서의 영향을 확인한다. 이 도구는 주행 명령을 보내지 않으며 결과의 `motion_authorized`는 항상 false다. **PASS만으로 출발하지 않는다.**

## 1. 상판을 올리기 전

- C·D와 점검 시간을 맞춰 구동을 차단하고 로봇을 고정한다. 자동 주행, 원격 조작, SIM, 기록 재생을 모두 종료한다. C가 센서와 오도메트리를 준비한다.
- 같은 장소에서 바퀴 위치와 방향을 표시한다. 주변 물체와 사람 위치도 고정한다. 빈 공간은 원래 반사가 없어 가림을 판별할 수 없으므로 여러 방향에 고정된 반사면이 있는 장소를 쓴다.
- PC와 로봇 시각을 동기화한다. 아래의 3은 팀 실차 도메인 예시다. 실차용 새 터미널에서 저장소 루트부터 시작한다.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep check --from-paths src --ignore-src
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=3
out=$(mktemp -d "$HOME/moveit-static.XXXXXX")
echo "$out"
ros2 run mission_manager real_preflight --mode REAL --output "$out/before.json"
```

상판과 적외선 센서가 없을 때는 여기까지만 관측한다. 점검 중 약 50 ms 간격으로 발행자 수를 확인한다. `/clock` 발행자를 관측하면 결과를 저장하지 않고 중단한다. `publisher_conflicts`에 `cmd_vel`, `scan`, `odom` 중 하나라도 있으면 발행자가 일시적으로 둘 이상이었으므로 재점검한다. `bag_slots` 중복은 센서 상태 미확인으로 처리한다. 발견 지연이나 조회 사이의 짧은 변화는 놓칠 수 있다.

`slots`의 두 값이 `null`이면 미수신 상태로 기록한다. MOCK 점검 또는 공항 SIM 웹 게이트웨이는 별도 터미널에서 비어 있는 전용 도메인(0·3 제외)을 고르고 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 설정한 뒤 `unset ROS_STATIC_PEERS`를 적용한다. 외부 정적 피어가 있으면 두 도구 모두 ROS 초기화 전에 중단한다.

## 2. 기둥 4개와 적재함 장착 후

전원을 끄고 장착한다. 60mm 기둥과 높이 약 40mm인 LDS-02의 명목 차이는 20mm다. 볼트 돌출, 판 처짐, 케이블과 회전부 간섭, 비상 정지 접근성을 실측한다. 같은 자세에서 구동 차단을 유지하고 센서만 다시 준비한다.

```bash
ros2 run mission_manager real_preflight --mode REAL \
  --baseline "$out/before.json" --output "$out/after.json"
```

- 기본 5초 동안 /scan과 /odom 발행자가 각각 하나이고 시각이 증가하는 최근 표본이 각각 5개 이상이어야 한다. 마지막 표본은 1초 이내여야 한다. 시작점 대비 2cm, 평면 속력 0.02m/s, 회전 속력 0.05rad/s를 넘으면 정지 비교를 보류한다. 모두 점검용 기준이다.
- 233·234개처럼 표본 수가 바뀌어도 레이저 좌표계의 2° 단위로 가장 가까운 유효 반사를 집계한다. 30cm 너머 반사가 장착 전 80% 이상에서 장착 후 20% 이하로 줄어든 방향은 `review_angles_deg`에 나온다. 358°와 0°는 이웃이다. 각도는 로봇 전방과 일치하는지 TF로 확인한다.
- 가림 후보가 있으면 실제 기둥 방향과 비교해 배치를 조정하고 새 파일명으로 재측정한다. 후보가 없어도 사각이 없다는 증거는 아니다. 누락된 구간을 보간해 주행 가능 공간으로 쓰지 않는다.
- `cmd_vel_publisher_count`는 점검 종료 시점의 발행자 수다. 같은 타입이어도 둘 이상이면 종료 코드 1을 반환한다. 발행자가 있으면 C와 D가 `ros2 topic info /cmd_vel --verbose`로 출처를 확인한다. 0개여도 나중에 다른 발행자가 생길 수 있다.
- /cmd_vel 양쪽의 메시지 타입이 다르면 점검한다. 발행자나 구독자가 없으면 타입 호환성은 미확인이다. 정지 점검은 제동 확인을 대신하지 않는다.

## 3. 적외선 센서 도착 후

C가 Pi에서 배선과 입력을 확인한 뒤 `ros2 run mission_manager bag_slot_publisher`를 한 번만 실행한다. 작업자가 각 상태를 만든 뒤 아래 명령을 한 줄씩 실행한다. 왼쪽 숫자가 1번 칸이고 1은 빔 차단이다.

```bash
check_bins() { ros2 run mission_manager real_preflight --mode REAL --expect "$1" --output "$out/$2.json"; }
check_bins 00 empty
check_bins 10 first
check_bins 11 both
check_bins 01 second
check_bins 00 cleared
```

마지막 5개 신호가 안정적이고 두 칸 모두 예상과 일치해야 한다. 미수신은 빈 칸이 아니다. 두 칸 동시 적재는 정지 감지 시험에만 쓴다. 각 명령의 종료 코드 0은 해당 관측 조건 충족, 1은 재점검을 뜻한다. 비교 불가나 설정 오류는 원인을 고친 뒤 다시 측정한다. 기존 파일을 덮어쓰지 않는다.

## 4. 실제 출발 전 남은 조건

C의 장치 상태와 D의 위치·Nav2 준비 신호, 실차 정지 및 정지 확인 방법을 합의하고 연결한다. 통신이 끊겨도 실제로 멈추는지 현장에서 별도 확인한다. 강의실 지도·좌표·비용표 일치와 안전 정지를 검증한 뒤 담당자 입회하에 단일 목표부터 확인한다. 공항 SIM의 모의 준비 신호나 목표 취소를 실차 안전장치로 쓰지 않는다.

**배선 점검 주의** — GPIO 내부 풀업을 사용할 때 신호선 단선과 정상적인 HIGH 입력은 소프트웨어에서 같아 보일 수 있다. ROS 메시지 미수신 검사만으로 단선을 탐지할 수 없다. 장착 후 각 빔을 직접 가리고 열어 표시와 대조하고, 배선 이상이 의심되면 운행을 보류한다.
