# Waffle 펌웨어와 #69 승인 경로 확인

이 실험에서 답하려는 질문은 호스트가 응답을 잃거나 접속이 끊겼을 때 보드가 어떤 조건에서 구동을 막는지다. 아래 절차는 **장치 없이 빌드와 검사를 수행한다.** 저장소의 기본 브링업, 시스템 라이브러리, 실물 OpenCR은 변경하지 않는다.

## 재현 환경

UTM Ubuntu 24.04 ARM64에서 Arduino CLI 1.3.1, GNU Arm Embedded 13.2.1, newlib, Python 3.12, Git, 호스트 g++를 사용했다. 두 원본은 아래 커밋에 맞춘 깨끗한 로컬 Git 사본이 필요하다. Arduino CLI의 패키지·라이브러리 인덱스는 미리 준비한다.

- [OpenCR 68ec75d](https://github.com/ROBOTIS-GIT/OpenCR/tree/68ec75d8a400949580ecf263e0105ea9743b878e)
- [Dynamixel2Arduino 0.8.2](https://github.com/ROBOTIS-GIT/Dynamixel2Arduino/tree/89f1387f6973a4acf4911785d741db2b99afa2bb)

저장소 루트에서 `OPENCR_SRC`와 `OPENCR_DXL_SRC`를 각각 해당 원본의 루트로 설정한다. `ARM_PREFIX`는 `bin/arm-none-eabi-g++`가 있는 설치 경로다. 각 빌드는 서로 다른 새 디렉터리를 사용한다.

```bash
(
  set -eu
  : "${OPENCR_SRC:?}" "${OPENCR_DXL_SRC:?}" "${ARM_PREFIX:?}"
  b=experiments/command_watchdog/board_interlock
  t=$(mktemp -d)
  export OPENCR_DXL_SRC
  export OPENCR_WAFFLE_SRC="$OPENCR_SRC/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2"
  python3 "$b/firmware_build.py" "$OPENCR_SRC" "$OPENCR_DXL_SRC" "$t/default" --gcc "$ARM_PREFIX"
  python3 "$b/firmware_build.py" "$OPENCR_SRC" "$OPENCR_DXL_SRC" "$t/inert" --gcc "$ARM_PREFIX" --exercise-input
  python3 "$b/firmware_build.py" "$OPENCR_SRC" "$OPENCR_DXL_SRC" "$t/buttons" --gcc "$ARM_PREFIX" --button-trial
  python3 "$b/firmware_build.py" "$OPENCR_SRC" "$OPENCR_DXL_SRC" "$t/timer" --gcc "$ARM_PREFIX" --motor-timer
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q "$b" "$b/../continuous/test_board_grant.py"
)
```

[빌드 도구](firmware_build.py)는 임시 사본에 두 패치와 빌드별 헤더를 적용한다. 컴파일러 의존성 파일로 Waffle 코어와 모터 드라이버 모두 해당 사본을 사용했는지 검사하고 ELF의 미해결 심벌을 확인한다. 출력물은 로컬에만 보관한다. 기본·입력 모의·버튼 빌드는 실물에 설치하지 않는다. 별도 모터 감시 빌드만 모터 두 개를 분리한 보드에서 잠금 응답을 확인했다.

| 12월 29일 ARM 링크 결과 | 플래시 사용량 | 전역 변수 메모리 |
|---|---:|---:|
| 공개 원본 | 115,856 B | 80,372 B |
| 기본 잠금 | 114,368 B | 80,452 B |
| 입력 이후 분기 포함 | 119,960 B | 80,540 B |
| 내장 버튼 시험 | 120,552 B | 80,548 B |
| 모터 감시 | 123,400 B | 80,564 B |

기본 빌드는 차단 장치의 입력을 확인할 수 없어 토크 켜기를 거부한다. `--exercise-input`은 컴파일러가 승인 뒤의 분기를 제거하지 않도록 쓰기 경로가 없는 두 시험 변수를 사용한다. 핀을 배정하거나 승인을 만들지 않는다. 입력에 따른 상태 전환은 모의시험에서만 발생한다.

## 버튼 없는 모터 감시 빌드

`--motor-timer` 전용이다. [부팅 검사](motor_timer_setup.hpp)는 정지·토크 해제 상태의 양륜이 XM430-W210(1030), ID 1·2, 동일 펌웨어 38 이상인지 검사한다. 유효한 양쪽 감시값이 모두 0일 때에만 RAM 주소 98에 각각 5를 기록하고 다시 읽는다. 둘 다 이미 5면 유지한다. 좌우 불일치, 발동된 감시, 응답 설정 이상, 보류된 쓰기 등은 자동으로 해제하지 않는다. 기동 검사를 통과하면 이동 승인 전에도 정지 유지 토크가 걸릴 수 있다.

- 호스트와 보드는 각각 별도로 빌드한다. #69 전용 드라이버 사본을 다시 준비하고 별도 CMake 빌드에 `-DCMAKE_CXX_FLAGS=-DMOVEIT_MOTOR_TIMER`를 추가한다. 일반 브링업으로 대신 승인하지 않는다.
- 목표별 운영자 승인 후 [호스트](../continuous/board_grant.hpp)가 112·116의 상태와 요청 번호를 함께 읽는다. 정지 표본 4회 이상, 새 양축 0과 하트비트가 필요하다. 요청 번호는 144에 단일 4바이트 쓰기로 한 번만 돌려준다. 같은 번호의 승인 응답과 이후 새 0 명령을 대조한 뒤에만 이동 명령이 가능하다. 번호는 해당 부팅에서만 유효하며 사용자 인증 수단이 아니다. 재기동 후 이전 예약은 폐기한다.
- 보드의 명령·하트비트 만료 100ms와 [모터 통신 감시](https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/#bus-watchdog98) 5×20ms는 각각 다른 시점부터 센다. 모터 조회도 감시 시간을 갱신하므로 단절 시 최종 정지 처리 후 고장 상태에서 반복 조회를 멈춘다. 계속 패킷을 보내는 고장에는 모터 감시만으로 대응할 수 없다. 물리적 전원 차단과 실측 제동 시간은 별도로 확인한다.

## 내장 버튼 시험 범위

조립 뒤에는 보드 버튼에 접근할 수 없다. 주행 중 사람이 버튼을 눌러야 멈추는 운용을 가정하지 않는다. 통신 지연·단절 시 펌웨어 자체의 명령 만료와 정지, 모터 버스 고장 시 차단을 별도로 검증한다. 버튼 시험 빌드의 독립 정지 준비 입력은 비활성이다. 실제 모터의 감시 설정을 쓰거나 실물 주행을 허용하지 않는다.

- `--button-trial`은 분해 상태의 시험 후보이다. 양륜 정지 근거와 연속 0 명령이 있을 때 SW1 해제 40ms → 누름 관측 200ms 이상 → 해제 250ms 이상을 검사한다. SW2와 동시 입력, 부팅부터 누른 버튼, 40ms 초과 표본 공백, 재누름, 1.5초 초과 누름은 승인하지 않는다. 승인이 난 뒤에는 어느 버튼이든 잠근다. 시험값은 [초안-팀합의필요]다.
- 누르는 동안 26·27번과 112·116번을 함께 갱신한다. `reviewing`은 구동 권한이 없고, #69의 별도 `MOVEIT_BUTTON_TRIAL` 빌드만 이 상태에서 기존 0 명령을 유지한다. 이전 활성 승인이나 재연결 승인을 이어받지 않는다. 제스처가 여러 100ms 심사에 걸쳐도 잠금 근거가 끊기면 폐기한다. 해제 이후 새 심사를 한 번 소비하고 별도 호스트 조회와 새 양축 0을 요구한다. 기존 호스트 750ms 출발 한도와 사람의 조작 여유는 실증하지 않았다. 보드는 작업 번호를 알지 못한다. 호스트는 작업별로 연결 해제와 새 예약을 확인해야 한다.
- [USB 관측 스케치](button_probe/README.md)는 버튼 확인만 담당하며 Waffle 제어를 대체할 수 없다. [복구 파일](RECOVERY.md)은 제조사 배포본이다. Raspberry Pi에 SSH로 연결한 뒤 해당 Pi의 USB 포트와 대상 보드를 구분한다. USB 재인식과 보드 응답을 확인하기 전에는 성공으로 판정하지 않는다.

## 무엇을 확인했나

- [보드 모의시험](test_interlock.py)에서 부팅, 한쪽만 응답, 잘못된 축, 통신 단절, 지연, 정지 뒤 잔류 목표 재등장과 재접속을 검사한다. 모터의 동기 쓰기 성공 후에도 **새로운 양륜 목표와 실제 속도**를 읽어야 보드가 정지 확인 중에서 잠금으로 바뀐다.
- [패킷 시험](test_wire_packet.py)은 공개 DYNAMIXEL 라이브러리의 실제 디코더와 가상 USB를 연결한다. 174바이트 조회의 112·116 순서와 #69의 24바이트 쓰기에서 150~170의 여섯 항목을 대조했다. 잘못된 CRC는 콜백이 없어 기존 명령 유효 시간을 연장하지 못한다.
- [USB 응답](wheel_transport.hpp)은 Waffle의 상태 응답만 한 번 큐에 넣는다. 원본의 [가상 직렬 출력](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/variants/OpenCR/hw/driver/vcp.c#L66-L93)은 큐가 가득 차면 100ms 넘게 재시도할 수 있고 [패킷 처리기](https://github.com/ROBOTIS-GIT/Dynamixel2Arduino/blob/89f1387f6973a4acf4911785d741db2b99afa2bb/src/utility/slave.cpp#L697-L701)는 쓰기 결과를 확인하지 않는다. 전용 어댑터가 실패나 짧은 쓰기를 기억해 같은 루프에서 잠근다. 큐에 들어간 사실만으로 호스트 수신은 증명되지 않는다.
- [호스트](../continuous/board_grant.hpp)는 프로토콜 2를 요구한다. 구판의 즉시 잠금 표시를 거부하고 주행 철회 첫 관측부터 100ms 안에 잠금으로 돌아오지 않으면 해당 예약을 폐기한다. 정지 확인 중으로 바뀌어도 기한은 늘어나지 않는다.

## 현장 인계

[초안-팀합의필요] A·C가 승인 접점과 독립 차단 장치, 실제 모터·배선과 복구 방식을 확정해야 한다. [접점 예시](wheel_contacts.hpp)는 입력을 읽는 코드다. 보드나 모터 버스 자체가 멎는 경우에 물리적으로 전력을 차단하는 기능은 제공하지 않는다. 보드의 100ms는 명령 만료 조건이다. 실제 정지까지 걸린 시간과 거리, 재접속 후 정지 유지는 현장에서 별도로 측정한다.
