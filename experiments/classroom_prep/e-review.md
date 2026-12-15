# E 관제·현장 화면 답변 9건

[PR #37의 질문 순서](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/pull/37)로 정리했습니다. [#33의 A 게이트웨이](../../ros2_ws/src/mission_manager/WEB_SIM.md)와 E 화면을 함께 쓰는 공항 SIM 기준입니다. **먼저 8번 재승인과 3번 재출발을 구분해 확인해 주세요.**

| 번호 | A의 판정과 E에서 확인할 동작 | 근거 |
|---|---|---|
| 1 | **미배정 칸에 물건이 감지돼 정지한 경우** 비워도 경보만 해제됩니다. 확정 적재물이 빠진 기록이 없으므로 `bag_resume`은 없습니다. 현장 화면에서 출발을 허용하지 않고 관제에 알립니다. | [정지 조건](../../ros2_ws/src/mission_manager/mission_manager/navigation_services.py#L142-L181) · [정지 유지 시험](../../ros2_ws/src/mission_manager/test/test_bag_slots.py#L229-L246) |
| 2 | **다른 칸도 확인합니다.** 하역 대상만 비고 다른 칸은 배정과 일치해야 합니다. 어느 한 칸이라도 미확인이면 인계를 잠급니다. | [두 칸 판정](../../ros2_ws/src/mission_manager/mission_manager/node.py#L239-L261) · [오하역 시험](../../ros2_ws/src/mission_manager/test/test_bag_slots.py#L162-L177) |
| 3 | **재조회 중에는 잠깐 잠길 수 있습니다.** A는 D 조회를 시작할 때 이전 결과를 지우고, 요청 후 2초 미만인 정지 확인만 씁니다. 409면 상태를 새로 읽고 같은 시도가 다시 승인 가능할 때 직원이 누릅니다. 504도 상태부터 확인하며 자동 재전송하지 않습니다. | [조회·만료](../../ros2_ws/src/mission_manager/mission_manager/navigation_services.py#L112-L154) · [재출발 시험](../../ros2_ws/src/mission_manager/test/test_preflight.py#L158) · [E 응답 시험](../../web_control/tests/test_sim_gateway.py#L820) |
| 4 | **일반 인계 거부에는 사유가 없습니다.** A가 `outcome=rejected`만 주면 E는 거부 결과만 표시합니다. 현재 센서 상태를 과거 거부 사유로 단정하지 않습니다. | [A 응답](../../ros2_ws/src/mission_manager/mission_manager/web_gateway.py#L182-L186) · [E 기록](../../web_control/app/requests_service.py#L186-L212) |
| 5 | **[미확인] A 재시작과 주행 실패의 인과관계.** Jazzy의 [FollowPath 103](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_msgs/action/FollowPath.action)은 경로 무효, [ComputePathToPose 208](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_msgs/action/ComputePathToPose.action)은 유효 경로 탐색 실패입니다. 같은 목표 UUID로 D 결과와 Nav2 원문, A 재시작 시각을 대조해야 합니다. | [D 결과 처리](../../ros2_ws/src/amr_navigation/amr_navigation/gate1_mock.py#L369-L401) · [실패 후 보류 시험](../../ros2_ws/src/amr_navigation/test/test_report_retry.py#L116) |
| 6 | **주행 중 A 재시작** 시 기존 UUID를 조회합니다. 정지 기능이 켜져 있고 센서가 미확인이면 취소를 요청할 수 있습니다. 재시작 전 목표에는 가방 재출발 버튼이 없습니다. D가 도착을 확인한 경우에만 8번으로 넘어갑니다. | [복구 조회](../../ros2_ws/src/mission_manager/mission_manager/web_gateway.py#L147-L157) · [재시작 시험](../../ros2_ws/src/mission_manager/test/test_web_gateway.py#L152) |
| 7 | **실행 환경 차이입니다.** `slot_lab`은 2초 뒤 도착을 모의하며 주행 중 취소 경로가 없습니다. 공항 SIM의 `--sim-bag-stop`은 주행 중 신호가 미확인이면 해당 목표에 정지를 요청합니다. | [모의 주행](../slot_lab/run.py#L37-L57) · [SIM 취소 연결](../../ros2_ws/src/mission_manager/mission_manager/web_gateway.py#L249-L263) |
| 8 | **재승인 전 새 인계는 불가합니다.** D가 도착을 확인해도 `handoff_requires_run=true`면 PC와 현장 단말 모두 새 인계 버튼을 잠급니다. PC에서 미션 실행을 재승인한 뒤 센서 조건을 다시 봅니다. 기존 영수증은 같은 `event_id`로 조회 가능합니다. | [공통 버튼 판정](../../web_control/static/common.js) · [409와 영수증 시험](../../ros2_ws/src/mission_manager/test/test_web_gateway.py#L81-L149) |
| 9 | **한 미션 안에서 주문 추가는 가능하지만 다음 미션 자동 시작은 없습니다.** 마지막 인계 뒤 HOME 복귀 중·완료 시 새 주문은 거절됩니다. 한도는 신규 2단계를 포함해 대기 8단계입니다. 첫 접수 기준 4건이며 동시 적재량과 별개입니다. | [접수 조건](../../ros2_ws/src/mission_manager/mission_manager/web_gateway.py#L49-L75) · [접수 한도 시험](../../ros2_ws/src/mission_manager/test/test_web_gateway.py#L269-L280) |

**9번의 DB 선택** · 같은 운행을 복구할 때는 A의 `MISSION_DB`와 E의 `DB_PATH`를 각각 유지합니다. A만 같은 DB로 다시 띄우면 완료 상태도 복원됩니다. 새 회차는 기존 파일을 보관하고 A와 E를 각각 새 DB 경로로 시작합니다. [A 저장·복원](../../ros2_ws/src/mission_manager/mission_manager/persistence.py#L23-L54) · [E 실행 안내](../../web_control/README.md#L69-L76)

**추가 확인** · 3번의 1~3초 간격과 6번의 취소 원인은 해당 VM 로그로 확인해야 합니다. 5번이 재현되면 발생 시각과 `mission_id`, `attempt_id`, 목표 UUID, D·Nav2 로그를 함께 남겨 주세요.
