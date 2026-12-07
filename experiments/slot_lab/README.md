# 적재함 두 칸 · A와 E 로컬 연동 실습

**주행은 MOCK이다.** UTM 한 대에서 실제 Mission Manager와 E의 FastAPI·SQLite·WebSocket을 사용한다. A가 공항 비용표를 읽고 C의 기존 계산 함수를 별도 이름공간의 ROS 서비스로 호출한다. 목표는 로컬 대역에서 약 2초 후 도착한다. Nav2, 모터, Gazebo, 실제 D에 목표를 보내지 않는다. E의 기존 HTTP 어댑터를 사용하므로 관제 상단의 통신 모드는 SIM, A의 데이터 출처는 MOCK으로 표시된다.

## 1. 최초 준비

Ubuntu 24.04 / ROS 2 Jazzy에서 이 PR을 받고 저장소 루트로 이동한다. 기존 작업이 있다면 같은 폴더에서 브랜치를 전환하지 말고 따로 클론한다.

```bash
git clone -b codex/a-two-bag-slots https://github.com/waterhyunsu/SMART-LOGISTICS-AMR.git moveit-slots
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
