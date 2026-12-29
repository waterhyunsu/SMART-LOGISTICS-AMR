# C · 통신이 끊긴 뒤 누가 멈추는가

기준은 #72 → #68 → main 및 #69가 반영된 `0abce38`이다. #68 최종 HEAD는
`93bce01`, #72는 `e0d391e`, #69는 `571ec96`이다. 개인 VM 비교에 쓴 #68 단독은
`0848892`다. **실차 구동 보류.** 이 디렉터리는 검증 전용이며 설치·기동 경로가 없다.
[기존 현장 기록](../../../../docs/FIELD_STATUS.md)과 아래 MOCK 결과는 별도로 관리한다.

## 연결 표시와 바퀴 정지는 다른 사건이다

- [ROBOTIS Waffle 진입점][ino]은 Waffle 모델로 [공통 ROS 2 루프][run]를 실행한다.
  모델 20480, 모델 정보 2, ID 200, [펌웨어 번호 5][header]는 12/28 기록과 일치한다.
  설치 바이너리와 이 코드의 동일성은 **미확인**이다. 호스트 제한기 v5의 버전과 구분한다.
- [연결 판정][hb]은 주소 19의 **값 변화**를 본다. 같은 바이트 반복은 갱신 효과가 없다.
  정상 연결 상태에서 변화 없이 500ms 이상이면 주소 15가 꺼진다. 상태 전이 직후에는
  기준 시각을 다시 잡고 한 번 반환한다. 디버그 모드면 변화가 없어도 연결을 유지한다.
- [속도 쓰기][cmd]로 설정한 내부 목표는 연결이 끊긴 채 모터 제어 분기에 진입해야 지워진다.
  분기 간 최소 간격은 20ms다. 150·170의 선속도·각속도 레지스터를 지우는 동작은 없다.
  이후 버튼·RC100 입력까지 더하고 모터 연결 상태일 때 [양륜 목표를 일괄 쓰기][motor]한다.
  반환값으로 실제 바퀴 정지를 확인하지 않는다. 루프 지연·모터 버스 오류까지 포함해
  520ms 이내 정지를 보장할 수 없다.
- **재연결 경계** — 고정 시계에서 마지막 하트비트 변화가 3ms, 연결 해제가 503ms,
  다음 모터 갱신이 520ms였다. 505ms에 변화가 다시 보이면 이전 목표가 남았다.
  520ms에 먼저 내부 목표를 지운 뒤 521ms에 재연결하면 0을 유지했다.
  공개 소스의 분기 가능성을 보인 예다. #69가 스스로 재출발하거나 실제 기체가 움직였다는 관측은 없다.
- **PC ↔ Pi** — PC 또는 DDS가 끊겨도 Pi가 하트비트를 계속 바꾸면 보드는 만료를 감지하지
  못한다. [순정 Jazzy 예제][tb3]의 100ms 타이머는 속도 콜백과 별개다.
  [#69의 SDK 경로](../../continuous/sdk_leg.hpp)는 최초 연결 표시·잔류값·양륜 상태를 검사하고
  [현재 쓰기 응답과 기한](../../continuous/local_link.hpp)을 확인한 뒤에만 갱신한다.
  연결 단절·잔류·디버그·잘못된 회신이 있으면 새 구동을 허용하지 않는다. 감시기와 순정 노드를 동시에 연결하지 않는다.
- **Pi ↔ OpenCR** — 완전 단절이나 유일한 쓰기 프로세스 강제 종료 때 호스트의 0 전달을
  기대할 수 없다. 보드 루프, 별도 입력, 모터 버스와 독립 차단 수단 모두 확인 대상이다.
  12/28 정지 관측 3회의 연결 표시 해제 구간은 합쳐서 492.69~529.16ms 범위였다.
  정지 상태로 관측했으므로 제동 시간과 거리는 알 수 없다.

[ino]: https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/examples/turtlebot3_waffle/turtlebot3_waffle.ino
[header]: https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/include/turtlebot3/turtlebot3.h#L39-L40
[run]: https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L574-L639
[hb]: https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L931-L968
[cmd]: https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L815-L821
[motor]: https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3_motor_driver.cpp#L190-L238
[tb3]: https://github.com/ROBOTIS-GIT/turtlebot3/blob/c5b08c4e58327617071a9438c8dca7d289fe480a/turtlebot3_node/src/turtlebot3.cpp#L225-L268

## 100ms 원인 분리

[개인 Ubuntu VM 기록](../comparison/vm.md)의 #72 공통 비교는 48/75 통과다.
미통과 27건 중 25건은 **보고 조회 시각 − 마지막으로 반영된 정상 쓰기 응답 시각**이
100ms 이상이었다. 최댓값은 368.83ms다. [판정 순서](../bridge.hpp)는 기존 오류를 먼저 본다.
직접 `ack_age` 6건, 이미 오류인 `worker` 19건(감시 17, 응답 1, 정체 1), `cycle` 1건,
최종 보고 없음 1건이다. 이 요약만으로 VM 스케줄링과 SDK 지연의 기여도를 확정할 수 없다.

| 분리한 조건 | 유지할 판정 |
|---|---|
| 이전 ACK 후 49ms 대기 + 다음 쓰기 50 / 51ms | 99ms 허용, 100ms 차단. 개별 쓰기가 짧아도 간격은 초과할 수 있다. |
| 판정 10ms 뒤 ACK, 그 뒤 90ms에 보고 조회 | ACK는 90ms여도 판정부터 100ms 경과해 `cycle` 거절. 100ms 뒤 조회는 `ack_age` 거절. |
| 마지막 ACK 후 100·118·150·369·582ms 공백 | 고정 시계에서 모두 잠금, 하트비트 불허, 재입력해도 구동 불가 |
| 새 명령 150ms 이상, 기존 명령 200ms 만료, 직전 바퀴 관측 180ms 이상 | 입력 거절 또는 구동 종료. #69의 관측부터 응답·갱신까지 65ms 제한도 유지 |

[판정기](../../continuous/session.hpp)와 [쓰기 완료 검사](../../continuous/driver_cycle.hpp)는
서로 다른 시점을 검사한다. #69에서 실패 처리 시점의 이전 ACK 경과를 #72의 보고 조회 경과와
섞지 않는다. 같은 호스트 단조 시계로 직전 수락 → 기상 → 읽기 시작·끝 → 쓰기 잠금 요청·획득 →
판정·반환 → 보고 조회를 맞춘다. 반환 실패는 성공 ACK로 집계하지 않는다. 독립 타이머 지연과
겹쳐도 단독 원인으로 확정하지 않는다. 장치 간 단조 시각을 직접 빼지 않는다.

## 12/29 · C의 독립 재시험

| 실행 환경과 범위 | 성공 | 실패 | 미실시 |
|---|---:|---:|---:|
| Debian 13 x86_64, Python 3.12 · 기존 #68·#72 OpenCR 24건과 시각 분석 5건 | 29 | 0 | 0 |
| 같은 환경 · C++ 고정 시계 `driver_cycle_test` 실행 파일 | 1 | 0 | 0 |
| Ubuntu 24.04 x86_64 격리 컨테이너 · #69 `test_leg_worker` 장기 시험 제외 | 57 | 0 | 0 |
| 같은 컨테이너 · 신규 PTY 10건과 소스 분기 10건, 동일 조건 재검사는 중복 집계 제외 | 20 | 0 | 0 |
| 같은 컨테이너 · 실제 시계 PTY 75cm 전진과 별도 복귀를 한 묶음으로 3회 | 0 | 3 | 0 |
| REAL · 보드 독립 정지, 재연결 잠금, 바닥 저속 제동 | 0 | 0 | 3 |

- 기존 시험에서 첫 구동 전 양륜 누락, 구동 중 누락·이전 표본 재사용, 명령 만료,
  입력 침묵과 정지 응답 유실을 확인했다. 잠금과 0 시도, 0 ACK 뒤 새 양륜 정지 표본 4개에
  근거한 정지 확정을 구분한다. 실제 읽기 성공만으로 양쪽 모터 값의 신선도까지 보장되지 않는다.
- [신규 PTY](test_loss.py)는 #69 `serve_sdk_leg`의 BENCH 경로다. 비영 출력 후
  소유자 소켓 닫힘·무응답·보드→호스트 응답만 유실의 세 조건에서 0이 모의 보드에 도달했다.
  마지막 경우는 응답이 없으므로 정지 확정 불가다. 양방향 직렬 차단에서는 0 시도가 전달되지
  않았고 강제 종료에서는 후속 쓰기가 없었다. 두 조건 모두 정지 모델이 없으면 700ms 뒤에도
  모의 속도가 남고, 단순 하트비트 모델에서는 500ms 이상 650ms 미만에 0이 됐다.
  네 경우 모두 잔류 명령을 지우지 않은 채 같은 포트에 새 프로세스를 붙여도 하트비트 추가와
  무승인 비영 쓰기는 없었다. 소유자 소켓은 PC 네트워크를 대체한 로컬 입력이다.
- [소스 분기](test_waffle.py)는 검증한 공개 파일에서 타이머·연결·목표 합산·모터 갱신 부분을
  그대로 컴파일한다. 시간과 이미 해석된 입력을 주고 모터 호출을 기록한다. 하트비트만 유지,
  디버그, 버튼, 모터 전달 실패, 루프 정체, 초기 전이와 재연결 경계도 포함한다.
  잔류 위험을 재현한 검사가 성공해도 하드웨어 안전 판정으로 세지 않는다.

### 장기 시험 중단 내역

| 회차 | 중단 위치와 원인 | 관측 주기 ms | 직전 ACK 경과 ms | 독립 타이머 지연 중첩 ms |
|---|---|---:|---:|---:|
| 1 | 전진 완료, 복귀 1826번째 읽기 응답 없음, 읽기 46.418ms | 73.261 | 68.601 | 0.00 |
| 2 | 전진 140번째 읽기 응답 없음, 읽기 54.185ms | 78.543 | 77.511 | 58.21 |
| 3 | 전진 92번째 쓰기 실패, 판정 종료부터 실패 반환까지 35.714ms, 사유 3 | 77.957 | 77.260 | 도구 제외 |

구간마다 새 PTY를 사용했다. 2·3회는 복귀 진입 전 중단됐다. 세 중단 구간에서 연속 비영 쓰기
사이의 누락 읽기는 모두 0건이다. 실패 시 실제 정지 근거가 없고 이 시험에서는 Nav2를 사용하지 않았다.
공용 PC의 과거 성공과 환경이 다르다. 여기서는 100ms 전에 이미 SDK 경로가 실패했다.
[Linux SDK][linux]의 [프로토콜 2][proto] 계산상 1Mbps에서 172바이트 읽기 대기 기준은
`34 + (172 + 11) × 0.01 = 35.83ms`, 일반 쓰기 응답은 `34.11ms`다.
검사 시점과 스케줄링에 따라 함수 반환은 더 늦을 수 있다. 3회차의 실패 반환만으로 응답 유실 원인을
특정할 수 없다. A·C가 다음 동일 조건 대조에서 SDK 결과 코드, 모의 포트의 요청 수신·회신 완료,
호스트 읽기 시작·종료와 각 쓰기 성공 여부를 함께 남긴다. 기한 연장이나 자동 재시도는 적용하지 않는다.

[linux]: https://github.com/ROBOTIS-GIT/DynamixelSDK/blob/1710dbd784d0ccf59ce1cdb3ac85a811e6726b06/c%2B%2B/src/dynamixel_sdk/port_handler_linux.cpp#L187-L205
[proto]: https://github.com/ROBOTIS-GIT/DynamixelSDK/blob/1710dbd784d0ccf59ce1cdb3ac85a811e6726b06/c%2B%2B/src/dynamixel_sdk/protocol2_packet_handler.cpp#L450-L462

## 격리 재현

저장소 루트에서 실행한다. Linux x86_64, Python 3.12, pytest, g++ C++17, Jazzy 메시지
헤더와 rcutils가 필요하다. `TB3_SOURCE`는 [검증용 TurtleBot3][tb3]의 `turtlebot3_node`,
`DXL_CPP`는 [SDK][linux]의 `c++` 디렉터리로 `build/linux64` 공유 라이브러리를 미리 빌드한다.
`OPENCR_WAFFLE_SRC`는 [고정 OpenCR][ino]의 `arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2`
디렉터리다. 헤더와 cpp의 줄바꿈 정규화 후 해시가 달라지면 중단한다. 자동 다운로드는 없다.
이 시험은 읽기 전용 소스, 임시 실행 파일, 가상 포트만 사용한다. 누락된 의존성으로
건너뛴 검사는 미실시로 기록한다.

```bash
(
set -eu
: "${OPENCR_WAFFLE_SRC:?}" "${TB3_SOURCE:?}" "${DXL_CPP:?}"
export OPENCR_WAFFLE_SRC TB3_SOURCE DXL_CPP
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
unset MOVEIT_TEST_JAZZY_SDK
export MOVEIT_TEST_GUARD_PTY=1 MOVEIT_TEST_SDK_LEG=1
p=experiments/command_watchdog
out="$(mktemp -d)"
g++ -std=c++17 -pthread -Wall -Wextra -Werror -pedantic -fsanitize=undefined \
  -fno-sanitize-recover=all "$p/continuous/driver_cycle_test.cpp" -o "$out/cycle"
"$out/cycle"
python3 -m pytest -q -p no:cacheprovider "$p"/opencr/test_*.py "$p/continuous/test_pty_timing.py"
python3 -m pytest -q -p no:cacheprovider "$p/opencr/stop_evidence"
timing=experiments.command_watchdog.continuous.pty_timing
python3 -m "$timing" -p no:cacheprovider -q "$p/opencr/stop_evidence"
python3 -m "$timing" -p no:cacheprovider -q "$p/continuous/test_leg_worker.py" -k 'not two_pty_legs'
export MOVEIT_TEST_TWO_LEGS=1
rc=0
for runner in "$timing" "$timing" pytest; do
  python3 -m "$runner" -p no:cacheprovider -q "$p/continuous/test_leg_worker.py::test_two_pty_legs" \
    || { rc=1; echo "CHECK $runner"; }
done
exit "$rc"
)
```

## 현장 승인 전 확인표 · A와 조율할 초안

1. **A·C**가 설치 이미지 출처, 단일 쓰기 주체, 디버그 해제, 대체 입력 차단, 전압·토크·통신·
   양륜 상태를 확인한다. 구동 차단 상태에서 독립 차단 수단과 담당자를 먼저 확인한다.
   기체 고정·바퀴 지면 분리·접근 통제·외부 관측이 불가능하면 진행하지 않는다.
   허용 정지 시간·거리, 판정 오차와 긴급 차단 시점을 승인 전에 합의한다.
2. **C·D**는 별도 승인을 받은 시험대에서 무적재 최저 승인 속도로 한 조건씩 관측한다.
   상위 지시 중단, Pi 프로세스 상실, 보드 통신 상실은 분리한다. 단절을 만들려고 움직이는 기체의
   배선을 만지지 않는다. 사전에 검토한 차단 장치와 외부 양륜 관측을 사용한다.
   어느 바퀴라도 한도를 넘거나 관측이 끊기면 즉시 독립 차단 후 중단한다.
3. **기록**은 시험 ID, 버전, 단절 종류, 마지막 정상 명령·하트비트 변화, 단절 시점,
   연결 표시 해제, 0 시도·응답, 외부 영상 기준 좌·우 정지 시점, 더 늦게 멈춘 바퀴 기준 소요 시간,
   잔류 명령과 재접속 후 재구동 여부를 포함한다. 끊긴 링크로 읽지 못한 값은 미확인으로 둔다.
   단절 중 확인을 위해 다른 발행자를 붙이거나 하트비트를 갱신하지 않는다.
4. **재연결**은 구동 차단 후 확인한다. 단절 중 다른 송신원이 없고, 재접속만으로
   이전 명령이 살아나지 않아야 한다. 잔류·불확실 상태는 잠그고 자동 재승인하지 않는다.
   정상 복구에는 새 0 응답과 그 이후 새 양륜 정지 4표본, 엔코더 범위 2틱 이내,
   외부 정지 근거, A의 새 승인이 필요하다. 직렬 단절 시 관측된 정지와 호스트의 정상 정지 보고를 구분한다.
5. **바닥 제동**은 시험대 통과 후 별도 승인한다. 외부 기준으로 실제 이동 거리와 방향 오차까지 잰다.
   독립 정지나 재연결 차단이 불확실하면 왕복을 보류한다. A·C는 보드에서 연결 상실 즉시 목표를
   지우고 재승인까지 잠그는 방안, 명령 자체의 수명 제한, 독립 하드웨어 차단 경로를 검토한다.
   설치 이미지·복구 계획과 안전 검토가 갖춰지기 전에는 변경하지 않는다.
