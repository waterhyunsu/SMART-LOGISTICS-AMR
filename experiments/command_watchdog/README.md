# Waffle Pi 속도 명령 만료 시험

이 디렉터리는 기체 내 컴퓨터에서 동작하는 **별도 시험용** 드라이버를 만든다. 빌드만으로 기본 Bringup은 바뀌지 않는다. 아래 현장 적용은 지정된 Waffle Pi 한 대에 한정한다. 기존 `turtlebot3_node` 설치본과 OpenCR 펌웨어는 유지한다. 개발용 시험 결과로 실물 제동·주행을 승인할 수 없다.

## 2026-12-21 기본 브링업 연결

[현장 인수 기록과 다음 점검 순서](../FIELD_HANDOFF.md)를 먼저 확인한다. 기동 전 보드 모델·펌웨어·장치 ID와 포트 독점 여부를 따로 확인한다. 런치는 살아 있는 라이다의 스캔 정체나 근접 물체를 감시하지 않는다. 현장 시험에서는 별도 감시를 사용했다.

기체의 Jazzy 환경에서 `ros2 launch turtlebot3_bringup robot.launch.py`가 [통합 런치](guarded.launch.py)를 가리키게 설치 영역의 링크 하나를 교체했다. 원본 소스, SIM, 공용 PC와 Nav2 설정에는 적용하지 않았다. **시동 후에는 잠금 상태다.** 끊김 없이 주행하는 Nav2·키보드 운용에는 사용할 수 없다. 기존 선택형 IMU 런치나 두 번째 드라이버를 함께 실행하지 않는다.

- 기체별 묶음에는 시험한 실물용 `turtlebot3_ros`, `waffle_pi.yaml`, `experiments/imu_drift/{ros_node,yaw}.py`와 네 파일의 상대 경로별 SHA-256을 담은 `sha256.json`이 있다. 런치는 이 묶음의 `robot.launch.py`로 배치한다. 해시와 환경이 맞지 않으면 실행하지 않는다. 매니페스트는 파일 혼용을 찾는 용도다.
- 상태 발행기와 LDS-02는 기존 패키지를 사용한다. 보정기는 원본 IMU와 양륜을 같은 시각으로 짝지어 발행한다. 드라이버 안에서 `diff_drive_controller`의 IMU 구독만 바꾼다. `/odom`과 `odom → base_footprint` TF는 이 드라이버가 발행한다.
- 보정기는 기동 5초 안에 짝이 없거나, 시작 후 250ms를 초과한 출력 공백이나 중복 센서 발행을 감지하면 오류로 종료한다. 구성 프로세스가 종료되면 런치 전체가 종료된다. 재시작이나 구동 승인을 자동으로 수행하지 않는다.
- 설치 후 기체에서 `ros2 launch turtlebot3_bringup robot.launch.py --show-args`와 아래의 링크 확인은 드라이버를 기동하지 않는다. 설치 영역을 다시 빌드하거나 환경을 바꾸면 기본 링크가 원본으로 돌아갈 수 있다. 실행 전 현재 연결과 해시를 확인한다.

```bash
entry="$(ros2 pkg prefix turtlebot3_bringup)/share/turtlebot3_bringup/launch/robot.launch.py"
readlink -f "$entry"
sha256sum "$entry"
```

시험 시점의 묶음 폴더 이름은 `waffle-guard-v5-20261221`이다. 그 안에 기존 대상을 가리키는 `original.link`와 내용 사본 `original.py`를 보존했다. 복구 시 C·D와 조율해 구동을 차단하고 모든 브링업을 종료한다. 기존 링크가 사본과 같은 내용임을 확인한 후 설치 영역의 링크를 원래 대상으로 복구한다. 원본으로 돌아가면 이 자동정지와 IMU 보정은 적용되지 않는다.

## 동작

아래는 **저장소의 새 시험 빌드** 기준이다. 2026-12-21 기체에 설치했던 v5에 이 변경이 적용된 것은 아니다. 기체 구성 변경과 실물 재시험은 C·D와 별도로 조율한다.

- Jazzy용 `turtlebot3_node` 2.3.7의 대상 파일을 SHA-256으로 대조한 뒤 새 디렉터리에만 복사한다. 기본 빌드는 새 가상 직렬 포트만 허용한다. 포트를 생략하면 종료한다.
- 시작 시 명령을 0으로 쓰고 응답을 확인한다. OpenCR 시동 시 수행한 자이로 보정을 사용하며 보정 진행 중에는 시작하지 않는다. `TwistStamped`만 받는다. 최초 실제 속도를 내보내려면 단일 발행자, 같은 발행자의 연속 정지 명령 3개 이상, 정지 속도 피드백 4개 이상, 기체 내 해당 프로세스의 일회성 승인, 승인 후 새로운 정지 명령이 필요하다. 시동과 재접속으로 승인이 생기지 않는다.
- 주행을 시작하면 이전 정지 근거를 지운다. 정지 출력의 쓰기 응답을 받은 뒤 읽기 시작한 양륜 속도가 연속 4회 모두 0이어야 한다. 정지 후보 구간 전체에서 각 엔코더의 최댓값과 최솟값 차이도 2틱 이하여야 한다. 이 조건이 갖춰지기 전의 승인은 폐기한다. 승인 후 출발 전에 바퀴가 움직여도 승인을 잃는다.
- 드라이버는 `/moveit/imu_corrected`와 `/odom`을 직접 구독한다. 보드 측정과 같은 시각의 두 메시지가 도착하고 원본 IMU·양륜·보정 IMU·오도메트리 발행자가 각각 하나로 확인되기 전까지 승인을 받지 않는다. 오도메트리 입력도 같은 시각의 보정 IMU와 양륜만 짝짓는다. 5초 안에 준비되지 않거나 발행자 중복·교체, 잘못된 프레임·수치·시각을 발견하면 잠근다.
- 독립 스레드는 ROS 콜백 실행 여부와 무관하게 마지막 짝과 발행자 확인 결과를 검사한다. 최초 수신 이후 250 ms 이상 새 짝이 없거나 발행자 확인이 지연되면 정지하고 잠근다. 전송 지연은 유효 시간에서 뺀다. 보정 프로세스가 살아 있어도 출력이 멈추면 같은 제한이 적용된다.
- 독립 스레드는 약 10 ms마다 직렬 포트를 확보한 **후** 만료 여부를 확인한다. 150 ms 이상 지연된 입력, 미래 또는 역순 시각, 발행자 변경, 허용하지 않는 속도는 거부한다. 명령 유효 시간 200 ms에서 전송 지연을 차감한다. 최대 1초 동안만 같은 속도를 유지할 수 있다. 0을 받거나 만료되면 새 승인이 필요하다. 이 시간은 실제 제동 시간의 상한을 보증하지 않는다.
- 토크 꺼짐, 버튼 입력, 보드 상태 이상, 전압 11.20 V 미만, 센서 시각 정지·역행, 180 ms 이상 피드백 공백, 읽기·쓰기 오류가 발생하면 시험을 잠근다. 이 값들은 시험 설계값이다. 드라이버는 토크를 켜지 않는다. 읽기 실패로 남은 이전 샘플을 새 측정으로 내보내지 않는다.
- 정지 명령의 쓰기 응답이 없으면 0을 다시 보내고 정상 연결 신호를 보류한다. 직렬선 단절, 기체 프로세스 전체 정지, 별도의 물리 버튼·조종기 입력까지 제어할 수는 없다. [ROBOTIS OpenCR 제어 코드](https://github.com/ROBOTIS-GIT/OpenCR/blob/master/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp)를 참고한다. 설치된 펌웨어의 실제 동작은 개별 시험으로 확인한다.

## 모의 시험 재현

Jazzy와 ROBOTIS 의존성이 설치된 환경에서 이 디렉터리로 이동한다. `TB3_NODE_SRC`는 위 버전의 원본 패키지 폴더다. 아래 절차에는 실제 포트, 기본 Bringup, 속도 발행용 공용 토픽이 필요 없다.

```bash
set -e
work=$(mktemp -d)
g++ -std=c++17 -Wall -Wextra -Werror watchdog_test.cpp -o "$work/watchdog_test"
"$work/watchdog_test"
python3 -B stage_driver.py "${TB3_NODE_SRC:?}" "$work/src/turtlebot3_node"
(cd "$work" && colcon build --packages-select turtlebot3_node --cmake-args -DBUILD_TESTING=OFF)
driver="$work/install/turtlebot3_node/lib/turtlebot3_node/turtlebot3_ros"
params="$work/src/turtlebot3_node/param/waffle_pi.yaml"
python3 -B probe_pty.py "$driver" "$params"
for fault in torque_off missing_imu missing_odom read_delay frozen_clock lost_ack lost_stop_ack \
  imu_hang odom_hang invalid_imu invalid_odom duplicate_odom replayed_imu
do
  python3 -B probe_pty.py "$driver" "$params" --fault "$fault"
done
```

`probe_pty.py`는 도메인 91, LOCALHOST, 임의의 토픽 접두사로 실행한다. 보정기는 저장소의 `ExactPairs`를 사용한다. 드라이버의 오도메트리 발행을 직접 검사하며, 오도메트리 중단 시험에서는 보정 IMU는 계속 발행한다. `mock_opencr.py`는 가상 직렬 포트로 DYNAMIXEL 2.0 패킷을 읽고 양륜 속도·엔코더 레지스터를 모의 갱신한다. 구동 후 양륜이 계속 도는 경우와 정지 측정이 충분히 쌓이기 전에 재승인을 시도하는 경우도 검사한다.

출력 중 `request_to_zero_ms`는 정지 요청부터, `sent_to_zero_ms`는 마지막 유효 구동 입력부터, `fault_to_zero_ms`는 장애 발생부터 가상 보드가 첫 0을 받은 시점까지다. 정지 명령 자체의 응답만 유실한 경우에는 첫 0 수신부터 첫 재전송까지를 `fault_to_retry_ms`로 기록한다. 쓰기 응답 유실·읽기 지연·보드 시각 정지는 첫 영향 패킷을 기준으로 하고 ROS 장애는 주입 시점을 기준으로 한다. 장애 후에도 정상 명령을 계속 보내며 정지 지연, 0 재전송과 재승인 거부를 확인한다. 이 수치는 가상 포트에서 측정한 패킷 전달 지연이며 실물 제동 성능은 미확인이다.

## 실물 판정 범위

C·D와 조율한 별도 시험에서만 실물용 빌드를 사용한다. 기체가 고정된 상태에서 양륜이 실제로 돌았다는 속도 및 엔코더 근거가 있어야 정지 반응을 판정한다. 토크가 꺼져 있거나 움직임이 없으면 미실시로 기록한다. 기체의 양륜 공중 정지, 실제 통신 경로 단절, 바닥 제동은 각각 별도 항목이다. 실제 제동 거리는 받침 위 시험이나 오도메트리만으로 판단하지 않는다. 원본 기록은 저장소 밖에 비공개로 보관한다.
