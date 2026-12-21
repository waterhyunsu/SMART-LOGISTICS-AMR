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

- Jazzy용 `turtlebot3_node` 2.3.7의 대상 파일을 SHA-256으로 대조한 뒤 새 디렉터리에만 복사한다. 기본 빌드는 새 가상 직렬 포트만 허용한다. 포트를 생략하면 종료한다.
- 시작 시 명령을 0으로 쓰고 응답을 확인한다. OpenCR 시동 시 수행한 자이로 보정을 사용하며 보정 진행 중에는 시작하지 않는다. `TwistStamped`만 받는다. 최초 실제 속도를 내보내려면 단일 발행자, 같은 발행자의 연속 정지 명령 3개 이상, 정지 속도 피드백 4개 이상, 기체 내 해당 프로세스의 일회성 승인, 승인 후 새로운 정지 명령이 필요하다. 시동과 재접속으로 승인이 생기지 않는다.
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
for fault in torque_off read_delay frozen_clock
do
  python3 -B probe_pty.py "$driver" "$params" --fault "$fault"
done
```

`mock_opencr.py`는 가상 직렬 포트로 DYNAMIXEL 2.0 패킷을 읽는다. 시뮬레이션한 레지스터의 바퀴 속도는 항상 0이다. 출력 중 `request_to_zero_ms`는 정지 요청에서 가상 보드가 0을 받은 시점까지, `sent_to_zero_ms`는 마지막 유효 구동 입력에서 0 수신까지다. 발행 유지 중 입력 중단과 발행자 제거를 구분한다.

## 실물 판정 범위

C·D와 조율한 별도 시험에서만 실물용 빌드를 사용한다. 기체가 고정된 상태에서 양륜이 실제로 돌았다는 속도 및 엔코더 근거가 있어야 정지 반응을 판정한다. 토크가 꺼져 있거나 움직임이 없으면 미실시로 기록한다. 기체의 양륜 공중 정지, 실제 통신 경로 단절, 바닥 제동은 각각 별도 항목이다. 실제 제동 거리는 받침 위 시험이나 오도메트리만으로 판단하지 않는다. 원본 기록은 저장소 밖에 비공개로 보관한다.
