# 강의실 무적재 이동 · 실차 전 A·D 연동 점검

S1 이동 요청과 취소가 각각 한 번만 전달되는지, A가 같은 목표의 도착 또는 정지 근거를 확인한 뒤에만 HTTP 결과를 확정하는지 점검한다.

[한 A 서버에서 E 물류 요청과 무적재 주행을 함께 확인하기](UNIFIED_MOCK.md)에서 같은 장부를 사용하는 실행 방법과 최종 보고 유실 시나리오를 확인한다. 웹 연동 검사 3건까지 실행하려면 해당 문서의 `--with-web` 절차를 사용한다.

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

## 단일 목표 취소와 정지 확인

위 명령은 [취소 연동 검사](test_cancel_to_d.py)도 실행한다. 이 검사에서는 [A의 NoLoadBridge](../../../ros2_ws/src/mission_manager/mission_manager/no_load_bridge.py)와 [D의 CancelableDispatcher](../../../ros2_ws/src/amr_navigation/amr_navigation/no_load_cancel.py)를 명시적으로 선택한다. HTTP와 ROS 콜백은 같은 실행 흐름에서 순차 처리한다. 작업 취소는 비상정지 기능으로 사용할 수 없다.

1. A는 D의 접수 응답과 Nav2의 목표 수락 보고를 모두 받은 후 해당 명령의 `can_cancel`을 켠다. 그 전에는 `409 cancel_unavailable`로 응답한다.
2. `POST /v1/navigation/commands/{command_id}/cancel`을 받으면 A가 먼저 `CANCELING`을 저장한다. D의 `cancel_navigation_goal` 서비스(`action_msgs/srv/CancelGoal`)에는 해당 UUID 하나만 전달한다. D는 원래 시도와 목표 핸들을 대조하고 전체·시간 범위·다른 물류 목표의 취소를 거절한다.
3. 같은 UUID에 대한 취소 수락과 최종 `CANCELED` 보고(오류 0)가 모두 도착한 뒤부터 A가 정지를 관측한다. D는 `lookup_goal` 요청에 답할 때 상위 목표와 하위 동작의 종료, 다른 활성 목표와 지연 송신이 없는지를 확인한다. A는 같은 시도와 조회 ID의 응답을 대조하고 정지 상태를 다시 확인한다.
4. 취소 완료 후에도 새 이동과 물류 작업은 잠긴다. 현장 확인과 재승인 후 별도 요청이 필요하다. 타임아웃이나 모순된 결과는 `REVIEW`로 남기며 자동 재전송하지 않는다.

| 가상 조건 | 기대 결과 |
|---|---|
| 취소를 두 번 누르고 하위 동작 종료와 정지를 확인 | 단일 목표 취소 1회, `CANCELED` |
| 상위 목표만 취소되고 하위 동작이 남음 | `REVIEW`, 뒤늦게 시작하는 하위 동작도 차단 |
| 오도메트리 수신 중단 또는 발행자 2개 | `REVIEW` |
| 취소 전달 전 이미 종료된 목표에서 같은 UUID의 성공 보고 수신 | `ARRIVED`, Nav2 취소 송신 0회 |
| 취소 응답이 성공 코드지만 취소 대상 목록이 비어 있음 | 이후 성공 보고가 와도 `REVIEW` |

[정지 판정](../../../ros2_ws/src/mission_manager/mission_manager/stop_window.py)의 MOCK 기준은 단일 `odom → base_footprint` 발행자, 원본·수신 시각 모두 2초 이상, 10개 이상, 간격·지연 0.25초 이하다. 누적 이동 2 cm 미만, 누적 회전 1° 미만, 선속도 0.001 m/s 미만, 각속도 0.001 rad/s 미만을 요구한다. 취소 확인 기한은 기본 6초이고 연동 검사에서는 3.8초다. 실차에서 보정한 값은 없다.

## 적용 범위

- [#51의 E·A 통합 MOCK](../operator/A1_MOCK.md)은 ROS 없이 점유만 확인할 때 사용한다. [통합 서버](UNIFIED_MOCK.md)는 기존 E FastAPI 물류 요청과 무적재 HTTP 대역 요청을 하나의 A 장부에서 처리하고, 무적재 목표를 D와 가짜 Nav2에 전달한다. E의 로컬 `/navigate` 화면부터 실차까지의 연결은 미확인이다.
- 일반 D 실행 설정은 그대로다. [MotionOwner](../../../ros2_ws/src/amr_navigation/amr_navigation/motion_owner.py)는 가짜 제어기의 하위 동작을 송신 전부터 결과 수신까지 추적한다. 실제 Nav2 내부의 FollowPath를 직접 관측하지 않는다. 실제 제어기 동작과 지연 송신을 빠짐없이 확인할 수단, 지도 버전 전달, C·D의 관측과 현장 정지·복구 절차가 준비될 때까지 REAL 연결은 보류한다.
- 실제 지도와 지점이 생기면 해당 원본으로 파일부터 다시 대조한다. [이전 강의실 SIM 기록](../../classroom_sim/2026-12-15/README.md)에서 S1은 네 차례 모두 Nav2 성공이었으나 월드 기준 정차 오차는 26.23~33.72 cm였다. 실제 위치 오차는 주행 결과와 따로 기록한다.
