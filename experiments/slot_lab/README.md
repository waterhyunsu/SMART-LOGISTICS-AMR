# 적재함 두 칸 · A와 E 로컬 연동 실습

**주행은 MOCK이다.** UTM 한 대에서 실제 Mission Manager와 E의 FastAPI·SQLite·WebSocket을 사용한다. A가 공항 비용표를 읽고 C의 기존 계산 함수를 별도 이름공간의 ROS 서비스로 호출한다. 목표는 로컬 대역에서 약 2초 후 도착한다. Nav2, 모터, Gazebo, 실제 D에 목표를 보내지 않는다. E의 기존 HTTP 어댑터를 사용하므로 관제 상단의 통신 모드는 SIM, A의 데이터 출처는 MOCK으로 표시된다.

## 1. 최초 준비

Ubuntu 24.04 / ROS 2 Jazzy에서 최신 main을 받고 저장소 루트로 이동한다. 기존 작업이 있다면 같은 폴더에서 브랜치를 전환하지 말고 따로 클론한다.

```bash
git clone https://github.com/waterhyunsu/SMART-LOGISTICS-AMR.git moveit-slots
cd moveit-slots
source /opt/ros/jazzy/setup.bash
# rosdep에서 python3-aiohttp 미설치가 표시되면 해당 패키지를 설치한다.
(cd ros2_ws && rosdep check --from-paths src --ignore-src && colcon build --symlink-install)
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r web_control/requirements.txt aiohttp
```

가상환경은 ROS Python 모듈을 읽을 수 있어야 한다. 패키지를 설치할 권한이 없어 시스템 aiohttp만 빠진 경우 가상환경에 aiohttp를 설치해 실행할 수도 있다. 이때 rosdep 검사에는 계속 미설치로 표시된다.

## 2. 실행과 조작

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
.venv/bin/python experiments/slot_lab/run.py
```

같은 PC에서 [두 칸 조작 화면](http://127.0.0.1:8012/lab/)과 [기존 관제](http://127.0.0.1:8012/)를 연다. 루프백 전용이며 다른 PC에서는 열리지 않는다. 다른 포트를 쓰려면 실행기에 `--port 8013`을 지정한다.

1. 두 칸이 ‘비어 있음’인지 확인하고 **예시 2건 등록 → 미션 실행**을 누른다. 먼저 관제에서 주문을 넣었다면 예시 등록은 생략한다.
2. S3 도착 후 2번 칸을 먼저 ‘감지됨’으로 바꿔 경고와 버튼 잠금을 확인한다. ‘미확인’에서도 잠겨야 한다. 2번을 다시 ‘비어 있음’으로 바꾼다.
3. 다음 표대로 조작한다. 감지 상태를 바꾼 뒤 각 단계에서 **인계 확인 버튼**도 한 번 누른다. 신호만으로 완료되지 않는다.

| 지점 | 조작 | 확인 후 1번 | 확인 후 2번 |
|---|---|---|---|
| S3 | 1번 감지됨 → 적재 확인 | S3 주문 | 비어 있음 |
| S4 | 2번 감지됨 → 적재 확인 | S3 주문 | S4 주문 |
| G8 | 2번 비어 있음 → 하역 확인 | S3 주문 | 비어 있음 |
| G7 | 1번 비어 있음 → 하역 확인 | 비어 있음 | 비어 있음 |
| HOME | 별도 인계 없음 | 비어 있음 | 비어 있음 |

4. 관제에서 인계 수락 4건과 HOME 복귀 완료를 확인한다. 같은 인계는 한 화면에서만 누른다. 응답을 잃으면 관제의 기존 요청 기록을 확인해 같은 이벤트를 재전송한다.
5. Ctrl+C로 종료한다. A와 E는 각각 메모리 DB를 사용한다. 새 미션은 종료 후 다시 실행한다.

자동 점검은 새 가상 실행기(기본 포트)가 대기 중일 때만 다른 터미널에서 실행한다.

```bash
.venv/bin/python -m pip install playwright
.venv/bin/python -m playwright install chromium
.venv/bin/python experiments/slot_lab/verify_browser.py
```

## 3. Raspberry Pi 정지 상태 입력 점검

GPIO를 점유하는 다른 프로그램을 종료하고 담당자와 실제 핀을 확인한다. BCM 17(물리 11번), BCM 27(물리 13번)을 각각 수신기 1·2의 신호에 사용한다. 공통 GND와 3.3V 입력 기준을 지킨다. GPIO에 5V를 연결하지 않는다. [Adafruit 설명](https://learn.adafruit.com/ir-breakbeam-sensors/circuitpython)의 오픈 컬렉터 수신기와 [GPIO Zero](https://gpiozero.readthedocs.io/en/stable/api_input.html)의 내부 풀업 설정을 전제로 LOW를 가림으로 해석한다. 실물에서 빈 칸과 가린 칸의 극성을 먼저 확인한다.

Pi에서 GPIO Zero와 보드에 맞는 핀 드라이버가 필요하다. Ubuntu에서 예를 들어 `sudo apt install python3-gpiozero python3-lgpio`로 준비하고 GPIO 접근 권한을 확인한다. GPIO 단독 확인에는 ROS나 E 웹이 필요 없다.

```bash
python3 ros2_ws/src/mission_manager/mission_manager/slot_input.py --gpio
```

50ms마다 읽어 3회 연속 같은 값을 확인한다. 변경 중에는 해당 칸을 즉시 null로 표시한다. 두 칸이 비었을 때부터 1번 차단 → 둘 다 차단 → 1번만 해제 → 둘 다 해제 순서로 아래 값을 확인한다.

```text
[false,false] → [true,false] → [true,true] → [false,true] → [false,false]
```

단독 점검을 종료한 뒤 **같은 Pi에** §1 환경도 있다면 §2 실행 명령 끝에 `--gpio`를 붙인다. 가상 입력 변경은 서버와 화면에서 모두 차단된다. 로봇 주행은 여전히 대역이다. 이 실행기는 Pi에서 별도 관제 PC로 신호를 전송하지 않는다.

**한계** 디지털 입력만으로는 수신기 선이 빠져 HIGH인 경우와 실제로 빔을 수신하는 경우를 구분하지 못할 수 있다. null은 읽기 실패·전환 중·관측 만료 등을 나타낸다. 가방 신원은 작업자가 대조한다. 물리적인 안전 정지, 실제 GPIO 극성·간섭, 실차 주행은 별도 현장 검증이 필요하다.

## 4. Pi 발행기와 PC 수신기 분리

정지 상태에서만 점검한다. Pi에는 Jazzy의 rclpy·std_msgs와 §3의 GPIO 환경, PC에는 §1 환경이 필요하다. 저장소 루트에서 시작한다. 두 기기의 시스템 시계를 동기화하고 같은 네트워크에서 다른 팀과 겹치지 않는 별도 도메인을 사용한다. 아래 107은 예시다. 실차 주행 도메인 3을 사용하지 않는다.

Pi에서 GPIO 단독 점검을 종료하고 실행한다. 아래 방식은 Pi에 전체 프로젝트를 빌드할 필요가 없다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
PYTHONPATH="$PWD/ros2_ws/src/mission_manager:$PYTHONPATH" python3 -m mission_manager.slot_topic
```

PC에서는 다음을 실행하고 http://127.0.0.1:8012/lab/ 을 연다. 주행은 로컬 대역으로만 처리되며 센서 조작 버튼은 잠긴다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
.venv/bin/python experiments/slot_lab/run.py --ros-input
```

- 한 대에서만 시험하려면 양쪽 모두 LOCALHOST로 설정하고 Pi 명령에 앞서 GPIO Zero가 설치된 환경에서 `export GPIOZERO_PIN_FACTORY=mock`을 설정한다. 이때 물리 입력은 시험하지 않는다.
- /bag_slots는 std_msgs/msg/Int8MultiArray로 1·2번 칸을 순서대로 보낸다. -1은 미확인, 0은 비어 있음, 1은 감지됨이다. QoS는 최신 1건, volatile, 수명 1초다. 발행자가 여럿이거나 길이·값이 틀리면 두 칸을 미확인으로 처리한다. DDS 송신 시각이 1초 이상 지났거나 100ms 넘게 미래면 폐기한다.
- 발행기를 종료하면 1초 후 두 칸이 미확인이 되고 새 목표와 인계를 보류해야 한다. 재연결하면 새 값으로만 판단한다. 주행 중 불일치 경보가 있었다면 원래 적재 상태를 먼저 복원한다. 칸 감지만으로 인계를 완료하지 않는다.

별도 프로세스 회귀 검증은 PC에서 다음과 같이 실행한다.

```bash
export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m pytest -q ros2_ws/src/mission_manager/test/test_{bag_slots,slot_input,slot_topic}.py
```

## 미하역 재알림과 두 화면 확인

위의 **가상 입력** 기본 실행기에서 [읽기 전용 인계 화면](http://127.0.0.1:8012/lab/monitor)을 함께 연다. G8에 도착하면 2번 칸에 짐이 있는 상태를 그대로 둔다. 30초 뒤 직원 재알림, 60초 뒤 관제 지원 요청이 표시된다. 2번을 비우면 직원 확인 대기로 바뀌고, 하역 확인 후에만 G7으로 넘어간다.

자동 재현은 주문이 없는 새 기본 가상 실행기를 시작한 뒤 다른 창에서 아래 명령으로 진행한다. 기본 검사보다 60초 이상 더 걸린다.

```bash
.venv/bin/python experiments/slot_lab/verify_browser.py --alerts
```

E가 받은 상태와 A의 화면을 대조하고, 새로고침해도 같은 알림 ID가 유지되는지 확인한다. [A의 알림 필드와 재개 조건](../../ros2_ws/src/mission_manager/WEB_SIM.md)을 참고한다.
