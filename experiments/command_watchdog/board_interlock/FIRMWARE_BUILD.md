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

- 기체용 [#69 호스트 빌드](../continuous/README.md#모터-감시-버전-재개)는 별도 폴더에서 `bash experiments/command_watchdog/continuous/live/build_motor_timer.sh`로 준비한다. CMake 옵션 `-DMOVEIT_MOTOR_TIMER=ON`이 모터 감시와 새 승인 응답을 함께 선택한다. 이 작업에는 기체 분해나 펌웨어 재설치가 필요 없다.
- 12월 29일 설치본에는 응답 수준(68)과 보류 중인 쓰기(69) 검사가 포함돼 있다. 모터를 연결하고 이 검사에 실패하면 원인을 확인한다. 실패 표시를 지우거나 감시값을 임의로 바꾸지 않는다.
- 추후 펌웨어를 실제 교체할 때는 모터 전원을 물리적으로 격리한다. 현 프로그램에서 보낸 정지·토크 해제는 [부트로더와 재시작](https://emanual.robotis.com/docs/en/parts/controller/opencr10/) 구간까지 보장되지 않는다. 기판에 접근할 목적은 모터 선 분리와 원복이다. 전원이 없는 상태에서 커넥터를 분리하며 단자를 서로 연결하지 않는다.
- 목표별 운영자 승인 후 [호스트](../continuous/board_grant.hpp)가 112·116의 상태와 요청 번호를 함께 읽는다. 정지 표본 4회 이상, 새 양축 0과 하트비트가 필요하다. 요청 번호는 144에 단일 4바이트 쓰기로 한 번만 돌려준다. 같은 번호의 승인 응답과 이후 새 0 명령을 대조한 뒤에만 이동 명령이 가능하다. 번호는 해당 부팅에서만 유효하며 사용자 인증 수단이 아니다. 재기동 후 이전 예약은 폐기한다.
- 보드의 명령·하트비트 만료 100ms와 [모터 통신 감시](https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/#bus-watchdog98) 5×20ms는 각각 다른 시점부터 센다. 모터 조회도 감시 시간을 갱신하므로 단절 시 최종 정지 처리 후 고장 상태에서 반복 조회를 멈춘다. 계속 패킷을 보내는 고장에는 모터 감시만으로 대응할 수 없다. 물리적 전원 차단과 실측 제동 시간은 별도로 확인한다.

<a id="stop-profiles"></a>
## 12월 30일 정지 진단 빌드와 첫 양륜 응답

위 재현 환경에서 새 출력 폴더를 사용한다. 두 빌드 모두 [부팅 진단](boot_observation.patch)과 [정지 진단](stop_observation.patch)을 포함한다. 기존 `--motor-timer` 단독 빌드와 구분한다. `--settling-trial`은 함께 사용할 수 없다.

```bash
b=experiments/command_watchdog/board_interlock
t=$(mktemp -d)
for profile in installed guarded; do
  python3 "$b/firmware_build.py" "$OPENCR_SRC" "$OPENCR_DXL_SRC" "$t/$profile" \
    --gcc "$ARM_PREFIX" --motor-timer --stop-profile "$profile"
  sha256sum "$t/$profile/build/turtlebot3_waffle.ino.bin"
done
```

| 빌드 | ARM 바이너리 SHA-256 | 기체 적용 |
|---|---|---|
| `installed` | `b7c86d179a93103acae9f7ef9f37e210008f3af08e72f47c83434c022c63e423` | 15시 13분 설치 기록과 일치 |
| `guarded` | `12061baa9984a1f3fbac1660927afd2424ac9287ff54dd3396f366509721dec5` | 미설치 |

[모의 보드](timer_cases.inc)에서 주행 후 19ms에 보낸 정상 정지 명령의 0 쓰기가 20ms에 끝나면 기존 루프가 같은 회차에 0을 다시 썼다. 또 정지 직전에 모터 감시값을 읽은 경우 마지막 하트비트의 100ms 만료 시각에도 모터를 조회했다. [수정 후보](stop_guard.patch)는 다음을 적용한다.

- 0 전송 직후에는 주기적 재전송을 막는다. 0 전송과 같은 밀리초에 돌아온 조회 차례는 모터 통신 없이 다음 루프로 넘긴다. 기존 정규 읽기 한 번에서 양륜의 목표와 실제 속도가 모두 0이어야 정상 잠금으로 돌아간다.
- 첫 조회 전후에 하트비트·양축·0 전송의 유효 시간을 검사한다. 100ms 만료, 확인 도중 새 하트비트나 USB 응답 실패, 누락된 응답, 잔류 목표·속도는 미확인 잠금으로 끝낸다. 새 승인 없이 움직일 수 없으며 고장 잠금 뒤에는 모터를 다시 조회하지 않는다.
- 명령 상실에 따른 고장 정지 경로는 유지한다. 0 전송 후 최대 한 번의 관측에서 `0xa449`가 기록되면 양륜 목표는 0이고 측정 속도는 둘 다 0이 아니었다. `0xa006`은 미확인 사유를 구분하지 않는다. `0xa55a`도 한 시점의 관측이다. 실제 제동 시간과 거리, 통신 단절 시 정지는 [미확인]이다.

## 정상 제동의 첫 잔속 표본 · 선택형 오프라인 후보

**기체에 설치하지 않았다.** 12월 29일 당시 소스에서 `--motor-timer`만으로 재빌드한 파일의 SHA-256이 그날 설치 기록과 일치했다. 현재 기체의 12월 30일 설치본은 위 `--stop-profile installed`로 재현한다. 아래 추가 옵션은 [정상 정지 처리](settling.hpp)와 [Waffle 루프 변경](settling.patch)을 임시 사본에만 적용한다. 위 재현 환경에서 새 출력 경로를 사용한다.

```bash
python3 "$b/firmware_build.py" "$OPENCR_SRC" "$OPENCR_DXL_SRC" "$t/settling" --gcc "$ARM_PREFIX" --motor-timer --settling-trial
```

- **설치본의 모의 재현** — 주행 중 정상 0 명령을 보낸 뒤 양륜 목표가 0이고 첫 응답의 왼쪽 속도만 1인 경우 곧바로 `inhibited`가 되고 모터 포트가 닫혔다. 기체에서 관측한 감속값은 아니다.
- **후보의 차이** — 즉시 구동 승인을 폐기하고 0을 전송한다. 정상 전송보다 늦게 시작한 첫 양륜 응답에서 양쪽 목표가 모두 0이고 속도만 남았으면 `stopping`을 유지한다. 다음 정규 조회 시점 이후 호스트가 112·116을 함께 읽고 보드가 응답 전송에 성공한 그 루프에서만 양륜을 한 번 더 읽는다. 대기 중 모터 쓰기·진단 조회·재승인은 막는다. 기존 100ms 감시 기준을 연장하지 않는다.
- **판정** — 두 번째 유효한 응답에서 양쪽 목표와 실제 속도가 모두 0이고 기존 감시 조건이 정상이어야 `locked`로 돌아간다. 새 구간에는 새 승인이 필요하다. 잔속 지속, 목표 잔류, 응답 오류, 기한 초과는 고장으로 잠근다. 통신 단절에 적용하는 기존 고장 정지 경로는 유지한다.
- **확인 범위** — ARM 링크 결과는 플래시 124,960 B와 전역 변수 80,580 B다. [모의시험](test_interlock.py)은 좌우 잔속, 지속 잔속, 무응답, 단편 조회, 기한 경계, 감시값 손실과 재출발 거부를 검사한다. 허용한 정상 조회도 모터의 통신 감시 시간을 갱신할 수 있다. USB 전송 성공은 호스트 수신을 보장하지 않는다. 실제 제동 거리와 시간, 전원·통신 단절 중 정지, 재기동 동작은 [미확인]이다.
- **재기동** — 이 후보는 기동·승인 절차를 바꾸지 않는다. 앱의 모터 드라이버는 전원 제어 핀을 켠 뒤 토크 해제를 시도하고 부팅 검사를 통과하면 정지 유지 토크를 켤 수 있다. 앱이 실행되기 전 부트로더 구간의 전원 차단·정지 유지는 이 패치로 보장할 수 없다. 재부팅 시 이전 예약과 승인 번호를 폐기한다.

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
