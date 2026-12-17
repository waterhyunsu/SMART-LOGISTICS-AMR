# 강의실 무적재 이동 · 실차 전 A·D 연동 점검

**확인할 질문은 하나다.** S1을 한 번 요청했을 때 D가 같은 목표를 한 번만 받고, 올바른 목표의 최종 성공만 A와 HTTP 응답에 반영되는가?

## 로컬에서 재현하기

Ubuntu 24.04 · ROS 2 Jazzy · Python 3.12에서 저장소 루트 기준으로 실행한다. 워크스페이스 빌드 의존성과 pytest, aiohttp, PyYAML, Pillow가 필요하다.

```bash
(
  set -e
  source /opt/ros/jazzy/setup.bash
  cd ros2_ws
  colcon build --symlink-install --packages-up-to mission_manager amr_navigation
)
bash experiments/classroom_prep/dispatch/run_mock.sh
```

[실행 스크립트](run_mock.sh)는 새 임시 디렉터리를 만들고 별도 셸에서 실행한다. 장비 주소나 사용자 입력을 받지 않는다. ROS 탐색은 `OFF`, 도메인은 96, 네임스페이스는 매회 새로 생성한다. A·D와 가짜 Nav2 액션 서버는 한 프로세스에 있고 HTTP는 임시 루프백 포트만 사용한다. 실제 Nav2 주행 서버, 속도 출력, Gazebo, 실차를 시작하지 않는다.

- [② 우회 SIM 자료](../../classroom_sim/2026-12-14/planning)에서 D의 지도 검사 결과와 B의 왕복 양식을 각각 새로 만든다. [원본 대조](../map/README.md) 후 지도 버전과 HOME·S1 좌표를 확인한다.
- [HTTP 연동 검사](test_http_to_d.py)는 A의 SQLite 장부, Jazzy `DispatchGoal` 서비스, D의 기존 송신 코드와 가짜 `NavigateToPose` 액션, `ReportGoalEvent`를 사용한다. 실제 지도·지점 버전 필드가 D 서비스에 없으므로 전송 전에 파일 해시와 D가 읽은 좌표를 별도로 대조한다.
- 첫 줄에 표시한 폴더에 `checked.json`, `pair/`, `mock.xml`이 남는다. 파일 검사의 `planning_performed`와 `motion_authorized`는 모두 `false`다. 이 단계에서는 경로 계획도 수행하지 않는다.

## 통과 기준

| 입력 | 확인할 결과 |
|---|---|
| S1 요청과 동일 ID 재전송 | HTTP 접수 한 건, D로 송신 한 번. UUID 및 목표 좌표가 일치한다. 수락 보고와 성공 보고, 오류 코드 0, D 접수 응답을 확인한 뒤에만 `ARRIVED`가 된다. |
| S1 도착 후 별도 HOME 요청 | 자동 복귀 없이 새 ID로 요청한다. 별도 HOME 목표는 빈 단계 ID를 쓰고, 새 UUID로 한 번만 전송한다. |
| 액션 거절·중단·결과 조회 실패 | 각 경우에 정지와 지연 송신 부재를 입증할 수 없어 `REVIEW`로 유지한다. 다음 이동은 거절한다. |
| 가짜 Nav2 비활성 | HTTP 409 `not_ready`, D 송신 0건이다. |
| [정적 TF의 뒤늦은 구독](test_static_transform.py) | 가상 변환을 먼저 한 번 발행한다. `transient_local` 구독으로 변환을 받고 기본 구독과 비교한다. 실제 로봇의 수신 여부는 [C·D 현장 절차](../stationary.md)에서 별도로 확인한다. |

접수 응답 지연, 늦은 이전 목표의 결과, 취소 의도 없는 취소 보고, 지도 변경과 저장 오류는 [A의 교환 순서 검사](../../../ros2_ws/src/mission_manager/test/test_command_exchange.py)와 [관측·결과 검사](../../../ros2_ws/src/mission_manager/test/test_nav_result_integrity.py)에서 검증한다.

## 적용 범위

- [#51의 E·A 통합 MOCK](../operator/A1_MOCK.md)은 기존 관제와 무적재 이동의 점유를 검사한다. 위 A·D 시험은 전용 HTTP 클라이언트로 요청한다. 두 시험을 통과해도 E의 로컬 `/navigate` 화면부터 실제 로봇까지 연결된 것은 아니다.
- D의 현재 서비스에는 무적재 목표를 취소하는 경로가 없어 이 시험은 `can_cancel=false`로 시작한다. A·D가 지도 버전 전달, 취소·정지 확인과 복구 방법을 합의하고 검증하기 전에는 REAL 연결을 열지 않는다.
- 실제 지도와 지점이 생기면 해당 원본으로 파일부터 다시 대조한다. [이전 강의실 SIM 기록](../../classroom_sim/2026-12-15/README.md)에서 S1은 네 차례 모두 Nav2 성공이었으나 월드 기준 정차 오차는 26.23~33.72 cm였다. 실제 위치 오차는 주행 결과와 따로 기록한다.
