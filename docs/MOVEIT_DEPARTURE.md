# MOVEIT 실차 시연 출발 조건

기준은 PR #94의 `692bdd3`에 12월 31일 변경을 반영한 `demo/moveit-departure`다. 행 번호는 이 브랜치의 소스를 따른다. 최신 실차 관측은 [현장 기록](FIELD_STATUS.md)에 있다. 이 문서의 로컬 결과로 실차 출발을 승인하지 않는다.

## 1. 출발 차단 조건

기체 내부의 F75 경로를 호출 순서로 정리했다. `field_owner.cpp`의 실행 순서는 `await_reservation` → 예약·발행자 연결 → `Supervisor::verify("preflight")` → 첫 `tick`이다. 표에서 필수는 안전 또는 동작에 필요한 판정, 간소화 가능은 같은 판정을 유지하면서 중복 구현을 줄일 수 있는 곳, 제거 후보는 해당 시연에서 불필요한 부가 기능이다.

| 단계 | 판정 위치 | 출발을 막는 조건 | 분류와 근거 |
|---|---|---|---|
| HOME 준비 | [onboard_home.py](../experiments/classroom_prep/real_field/onboard_home.py#L21) 21–72, [onboard_trip.py](../experiments/classroom_prep/real_field/onboard_trip.py#L23) 23–69 | 지도·AMCL·속도·상태·격자 발행자 변경, 정지 위치 미확정, F75 완료 기록 없는 복귀 | 필수. 다른 위치나 이전 목표로 출발하는 것을 막는다. |
| 정지 근거 | [direct_owner.py](../experiments/classroom_prep/real_field/direct_owner.py#L231) 231–233, 336–338, [stop_policy.py](../experiments/classroom_prep/real_field/stop_policy.py#L66) 66–121 | 구성 불일치, 실차 근거 누락, 부정 판정. 제동·명령 상실·보드 단절·재연결 보고서 확인 | 필수. 동일 구성에서 검토한 자료는 재사용한다. 네 항목을 한 파일에 담을 수 있다. |
| 정지 근거 중복 | direct_owner.py 231–233, 336–338 | 두 진입점의 동일한 사전 검사 | 간소화 가능. 공통 함수로 메시지를 통일할 수 있다. 앞단은 준비 전에 실패하고 안쪽은 직접 호출도 보호하므로 두 진입점의 검사를 유지한다. |
| 감독·센서 준비 | direct_owner.py 199–214, 234–277, [field_sensors.py](../experiments/command_watchdog/continuous/live/field_sensors.py#L108) 108–154 | 실행 파일·프로필 해시 불일치, 감독·시계·발행자 누락, 포트 중복 점유, 센서 기동 실패, 외곽 사용 시 센서 위치 누락 | 필수. 장치와 관측 출처를 한 세션에 묶는다. |
| 구동기 기동 | [field_owner.cpp](../experiments/command_watchdog/continuous/live/field_owner.cpp#L244) 244–291, 322–344, [peer_route.hpp](../experiments/command_watchdog/continuous/live/peer_route.hpp#L42) 42–99 | 실행 모드·컴파일 옵션·직렬 포트·감독 채널·로컬 DDS 환경 불일치, 8초 내 Nav2 발행자 미발견, 중복 발행·이전 목표 잔류 | 필수. 단독 구동과 명령 출처를 보장한다. |
| 보드 정지 표본 | field_owner.cpp 70–119, [ros_input.hpp](../experiments/command_watchdog/continuous/ros_input.hpp#L260) 260–282 | 시계 역행, 조회 지연, 보드 시각 반복·역행·공백, 보드 식별·토크·연결·버튼·디버그·하트비트·속도·명령 이상, 엔코더 범위 2틱 초과, 전압 범위 이탈 | 필수. 정지 중인 현재 기체의 상태를 확인한다. |
| 예약 대기 | field_owner.cpp 126–176, [intake.hpp](../experiments/command_watchdog/continuous/live/intake.hpp#L66) 66–124, 137–171 | 120초 내 예약 없음, 잠금 보고 누락·보호 잠금, 감독 소켓 단절, 비정상 패킷, 센서 출처·순서·시간·전압 오류, 미완성 묶음, 근접 반사 | 필수. 6개 신호, 완성된 정지 묶음 4개 이상, 최신 보드·배터리·스캔이 필요하다. |
| 예약 확인 | field_owner.cpp 158–169, 355–364, [field_proof.hpp](../experiments/command_watchdog/continuous/live/field_proof.hpp#L39) 39–48, [local_link.hpp](../experiments/command_watchdog/continuous/local_link.hpp#L78) 78–126 | 센서·정지 확인 순서 오류, 목표·계획·지도 버전·경로 길이·예산 불일치, 잘못된 발행자, 중복·역순 요청 | 필수. 승인된 목표와 실제 제어 구간을 일치시킨다. |
| 감독 증거 | field_owner.cpp 194–240, field_proof.hpp 66–105, local_link.hpp 44–55 | 목표·계획·단계·순번 불일치, 증거 만료, 중복 승인, 취소·연결 종료, 보드 간격 대기 실패, 재조회 후 잠금 누락, 50ms 내 정지 묶음 미완성 | 필수. 첫 `tick` 전에 재확인하고 첫 보드 조회도 직전 기준과 비교한다. |
| 현장 판정 | [onboard_supervision.py](../experiments/classroom_prep/real_field/onboard_supervision.py#L150) 150–186, [direct_inputs.py](../experiments/classroom_prep/real_field/direct_inputs.py#L141) 141–205, [navigation.py](../experiments/classroom_prep/real_field/navigation.py#L62) 62–78 | 지도·위치·오도메트리·시계·관측 격자 불일치, 감독자 부재, 다른 미션 점유, 미결 목표, 장애물·시야 미확인 | 필수. 운행 가능 여부를 실제 관측으로 제한한다. |
| 기둥 분리 | intake.hpp 106–121, [self_scan.hpp](../experiments/command_watchdog/continuous/self_scan.hpp#L42) 42–110, [direct_feed.py](../experiments/classroom_prep/real_field/direct_feed.py#L49) 49–68, [post_clearance.py](../experiments/classroom_prep/real_field/post_clearance.py#L20) 20–65 | 원본 근접점, 불일치한 스캔 쌍, 광선 시간·자세 근거 누락, 시야 미확인 | 필수. 기둥과 장애물 분리 및 시야 확인은 별도 판정이다. |
| 현장 승인 | direct_owner.py 118–168, [approval.hpp](../experiments/command_watchdog/continuous/approval.hpp#L20) 20–39, [board_grant.hpp](../experiments/command_watchdog/continuous/board_grant.hpp) | 계획 재확인·현장 승인 누락, 승인 만료·재사용, 바퀴 움직임, 비영 명령, 승인 번호 교환 실패 | 필수. 구간별 새 승인과 정지 상태가 필요하다. |
| 첫 주행 갱신 | [board_pump.hpp](../experiments/command_watchdog/continuous/live/board_pump.hpp#L72) 72–94, local_link.hpp 146–170, [session.hpp](../experiments/command_watchdog/continuous/session.hpp#L298) 298–377 | 관측 묶음·응답 지연, 명령·목표·센서 불일치, 저전압, 근접점, 정체, 속도·거리·회전·시간 예산 초과 | 필수. 만료된 입력으로 다음 명령을 계속 보내지 않는다. |
| 동일한 100ms 상수 | field_owner.cpp 58, 234 | 서로 다른 검사에 같은 숫자를 직접 사용 | 간소화 가능. 같은 보드 기준을 공유해 숫자 중복을 없애고 검사 위치는 유지한다. |
| 정지 점검 출력 | field_owner.cpp 177–191, 346–353 | `--inspect` 전용 집계와 프로필 비교 출력 | 제거 후보. 실제 주행 분기에서는 실행되지 않으므로 시연 전 별도 반복 호출을 생략할 수 있다. 진단 도구는 보존한다. |

## 2. 기한과 신선도

- **100ms** — `field_owner.cpp:58`의 `limit_ns`는 보드 조회 시작 간격과 SDK 응답 완료 기한에 적용된다. 234행은 첫 `tick`에서 마지막 정지 조회 시작 시각 `p.start`가 아직 유효한지 확인한다. 수치는 같고 기준 시점과 검사 대상은 다르다. 기존 234행의 숫자 100000000을 `Parked::limit_ns`로 통일했다. 명령 갱신은 `session.hpp:102,305`, 쓰기 응답 간격은 `driver_cycle.hpp:167`에서 별도로 검사한다. 명령 헤더의 유효 기한은 `session.hpp:119–122`의 200ms다.
- **180ms** — `session.hpp:53,147,178,275,343`의 원본 관측·계획·피드백, `feedback_join.hpp:95`의 결합, `intake.hpp:71,152,186`의 일반 센서와 정지 묶음에 적용된다. `field_replay.py:8,47–78`의 Python 센서 검사, `direct_feed.py:58,90`의 시야, `onboard_supervision.py:169`의 시계 확인, `direct_owner.py:284`의 장치 프레임에도 적용된다. C++ `Intake`의 /scan은 별도 500ms다. 이 값만 보고 전체 관측이 500ms까지 유효하다고 판단할 수 없다.
- **다른 기한** — `local_link.hpp:44–55,93,146–170`은 보드 갱신 대기 20ms, 대기 상한 50ms, 연결 후 패킷 대기 180ms, 응답 65ms를 구분한다. `board_pump.hpp:81`은 동기 센서 조합에 50ms를 적용한다.
- **현장 위험** — 기체 내부 DDS 전달 약 273~301ms와 발행 함수 약 298ms는 100ms와 180ms를 모두 넘었다. 원시 파일 기록을 끈 정지 관측에서도 위치 갱신 만료가 남았다. 지연 원인과 주행 중 재발 여부는 미확인이다. 만료된 표본을 연장하지 않는다. [실측 기록](FIELD_STATUS.md)은 12월 31일 항목에 있다.


## 3. 기둥 반사와 시야

- [정지 AMCL](../experiments/classroom_prep/real_field/stationary_amcl.py#L11) 11–24행은 위치 추정에만 우전 −57.5°~−51.5°, 150mm 이상 160mm 미만을 제외한다. [구동 입력](../experiments/command_watchdog/continuous/ros_input.hpp#L158) 158–192행은 0 초과 30cm 이하를 먼저 모두 센 뒤 같은 구간을 진단 후보로 표시한다. 기본 입력은 한 점만 있어도 차단한다.
- [선택형 분리기](../experiments/command_watchdog/continuous/self_scan.hpp#L10) 10–35, 65–110행의 `base_scan_mm_v2`는 실측 외곽과 기둥별 배선 반경을 요구한다. 우전 150~165mm, 좌후 120~121° 164mm와 122~124° 192~196mm는 후보 구간이다. 좌후는 반올림한 각도와 거리 기준이다. 해당 기둥의 반경과 관측 오차를 포함한 차체 내부 조건을 함께 만족해야 자체 반사로 분리한다. 기존 v1의 단독 반사 판정도 유지한다.
- [분리 출력](../experiments/command_watchdog/continuous/live/post_scan.cpp#L17) 17–45행에서 원본, 장애물, 시야를 별도 토픽으로 둔다. 기둥 뒤 시야는 미확인이다. [모의 검사](../experiments/command_watchdog/continuous/test_self_scan.cpp#L70)에서 기둥 반사만 있는 경우와 정면 25cm 장애물 한 점을 더한 경우를 구분했다. 현장 외곽 파일은 미확인이다.
- [시야 판정](../experiments/classroom_prep/real_field/direct_feed.py#L49) 49–68행과 [융합](../experiments/classroom_prep/real_field/post_clearance.py#L20) 20–65행은 LD08의 광선별 절대 취득 시각이 없으면 출발을 보류한다. 기존 데이터로 기둥 뒤를 빈 공간으로 확정할 수 없다.

## 4. 적재 계약과 전압

- [시연 설정](../ros2_ws/src/mission_manager/config/classroom_demo.yaml)은 `monitor_bag_slots=true`, `bag_slot_topic=/bag_slots`, 최대 두 칸을 명시한다. [node.py](../ros2_ws/src/mission_manager/mission_manager/node.py#L66) 66–86행의 기본값은 감시 꺼짐, 토픽 빈 문자열이다. [slot_topic.py](../ros2_ws/src/mission_manager/mission_manager/slot_topic.py#L39) 39–42, 78–94행은 `std_msgs/msg/Int8MultiArray`의 [1번 칸, 2번 칸] 순서로 0 빈칸, 1 적재, −1 미확인을 처리한다.
- [가상 센서 검사](../ros2_ws/src/mission_manager/test/test_slot_topic.py#L200)에서 두 주문의 각 단계마다 미확인 상태에서 인계가 거절되고, 일치하는 관측과 인계 확인이 모두 있어야 다음 단계로 넘어갔다. [web_gateway.py](../ros2_ws/src/mission_manager/mission_manager/web_gateway.py#L369) 369–388, 516–518행은 상태를 SIM으로 표시한다. [실측 목표 미리보기](../web_control/tools/classroom/demo_targets.py)는 지도 버전, 다섯 지점, A의 목표와 시도 번호를 확인한다. 실차 발송 연결은 미확인이다.
- 현장에서는 출발 전에 충전 상태와 **12.0V 이상**을 확인한다. 주행 중 범위는 **11.20~13.00V**다. [session.hpp](../experiments/command_watchdog/continuous/session.hpp#L321) 321행은 1120~1300cV를 사용한다. 최근 실차 값 11.21V는 출발 전 기준에 미달했다.

## 5. 현장 체크리스트

별도 현장 승인 이후 사용할 순서다. 필수 근거가 없거나 상태가 바뀌면 해당 단계에서 보류한다.

1. 충전 후 전압을 확인한다. 제어 담당자 한 명이 포트를 소유하고 양륜 정지와 OpenCR 진단을 확인한다. 현재 구성에 일치하는 정지 근거, 센서 출처, 시야, 관측 기한을 대조한다.
2. 기체 내부 Nav2에서 도킹을 제외하고 속도 발행자와 지도·위치를 확인한다. 정지 상태의 새 AMCL 표본 5개로 현재 위치와 방향을 HOME으로 기록한다. 전방 0.75m 및 회전 공간에 장애물과 미확인 영역이 없는지 확인한다.
3. F75 전용 설정은 `--f75-progress`로 선택한다. 10초 내 진행 기준은 0.04m 또는 0.25rad다. 직진 0.03m/s, 회전 0.10rad/s 한도를 유지한다. F75는 HOME 정면 0.75m에서 반 바퀴 돌아서는 목표다. 도착·정지 후 새 관측과 별도 HOME 목표로 복귀한다. 실제 이동거리와 최종 정지 위치를 기록한다.
4. 물류 시연은 실측 HOME·S1·S2·G1·G2와 두 칸의 실물 신호를 확인한 뒤 진행한다. 키오스크에서 S1→G1과 S2→G2를 접수하고 계획 순서를 확인한다. 두 수거가 먼저인 경우 휴대폰 적재 확인과 센서 [1,0] → [1,1]을 대조한다. 1번부터 인계하면 [0,1] → [0,0]을 확인한다. 실제 순서가 다르면 해당 주문에 배정된 칸을 따른다. 두 인계 완료와 빈칸을 확인한 뒤 별도 HOME 복귀를 기록한다.

## 6. 미확인

- 329432의 정지 재확인 실제 발동 여부, 실제 제동 거리·정지 완료 시각, 명령 상실 후 연속 정지, 보드 통신 단절 후 독립 정지, 재연결 뒤 잠금 유지.
- 배선 포함 실측 외곽과 센서 위치, 광선별 취득 시각, 기둥 뒤 공간, DDS 지연 원인과 실차 재발 여부.
- 적외선 실물 배선·발행자·칸 순서, 실측 지도 및 지점, 웹에서 실차로 이어지는 실행 경로, 실제 F75 왕복과 두 주문의 완료.
