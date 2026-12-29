# 정면 75cm와 HOME 목표 인계 검토

**오프라인 합성 시험 · [초안-팀합의필요]**. 저장소 루트에서 ROS 2 Jazzy 메시지 형식만 불러온다. 노드, 액션 클라이언트, 포트, 원장, 실제 지도는 열지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD:$PWD/ros2_ws/src/mission_manager:$PWD/ros2_ws/src/amr_navigation:$PYTHONPATH"
python3 -m pytest -qs experiments/classroom_prep/real_field/test_split_review.py -k two_separate
python3 -m pytest -q experiments/classroom_prep/real_field/test_split_review.py
```

첫 명령은 [합성 예제](test_split_review.py)에서 구간별 예상 시간과 IMU 여유, 최종 `reviewed` 목록을 보여 준다. 둘째 명령은 순서 역전, 중복, 이전 구간 기록 재사용과 정지 실패도 검사한다. 검토가 끝나도 `motion_authorized`는 항상 `false`다.

1. [SplitReview](relative_preview.py)는 `preview_75`로 확인한 시작 위치와 방향을 HOME으로 고정한다. [분할 회전](near_trip.py)은 F75에서 HOME을 향하고 복귀 후 원래 방향을 맞춘다. D의 `near_goal`과 기본 미리보기의 방향은 그대로다.
2. `prepare`는 구간별 새 명령 ID와 2초 미만의 승인 기록, 정지 관측, [TravelBias](../../imu_drift/travel_bias.py)의 보정 완료까지의 정지 표본을 비교한다. `message()`는 시각을 0으로 둔 검토용 `NavigateToPose.Goal` 사본이다. 두 목표의 UUID는 다르다.
3. `finish`는 같은 UUID의 수락·성공, 최종 FollowPath 성공, 별도 0 확인 기록과 도착 오차를 확인한다. 종료 후 2초 안에 유휴 관측을 시작하고 6초 안에 [2초 연속 정지](../../../ros2_ws/src/mission_manager/mission_manager/stop_window.py)를 확인한다. HOME 보정 표본과 승인 기록은 F75 인계 이후에 새로 필요하다. 입력 오류 후에는 그 검토를 이어갈 수 없고 새 객체는 F75부터 시작한다.

표본 시각은 한 세션의 단조 시계 나노초, `Observation.stamp`는 단조 시계 초다. 위치·오도메트리 헤더는 각 표본의 ROS 시각과 대조한다. 합성 기록의 승인·제동·장애물·종료 표시는 입력 가정이다. 보정 이후 실제 주행 중 센서 연속성, 지도와 통로, 물리 제동, 승인 진위나 재기동 후 원장 복원은 검증하지 않는다. 실제 제어와 연결하지 않는다.

## 다음 정지 점검 기록 모으기

각 점검은 기존 절차대로 개별 실행하고 비공개 폴더에 보관한다. 저장소 루트에서 [기체 검사](../../command_watchdog/continuous/README.md)의 한 회 출력, [시각 검사](STATIONARY_AMCL.md)의 동시 기록 세 개, [사각지대 대조](../../lidar_occlusion/SWEPT_SHADOW.md)의 `translated_view` 결과와 [지도 대조](near_trip.py)의 결과를 다음과 같이 요약한다.

```bash
python3 -m experiments.classroom_prep.real_field.offline_review \
  --board "$PRIVATE/inspect.log" \
  --timing "$PRIVATE/clock.json" "$PRIVATE/sensors.json" "$PRIVATE/echo.json" \
  --view "$PRIVATE/view.json" --trip "$PRIVATE/trip.json"
```

없는 항목은 해당 옵션을 생략한다. `missing`은 미수집 항목, `findings`는 개별 기록에서 발견한 문제, `requires_field_test`는 실제로 확인할 항목이다. 예를 들어 `inhibited`는 독립 차단 입력 또는 토크 준비 문제, `lock_report`는 보드 잠금 표시 누락·불일치, `parallax`는 두 위치의 배경 불일치, `forward_shadow`는 전진 시 여전히 관측되지 않은 영역을 뜻한다. 시각 기록 세 개는 같은 시험이어야 한다.

각 보고서는 독립적인 문제 목록이다. 서로 다른 기록을 하나의 주행 증거로 합치지 않는다. 요약에 좌표·주소·장치 식별값을 출력하지 않는다. 종료 코드 0은 요약 처리 완료만 뜻하며 항상 `motion_authorized=false`다.

## 도착 정밀도 검토 [초안-팀합의필요]

[D의 정차 양식](../../../ros2_ws/src/amr_navigation/config/stop_error_sheet.template.csv)을 비공개 위치에 복사해 시간순으로 기록한다. F75는 시험점이며 S1 실측 기록에 넣지 않는다.

```bash
PYTHONPATH="$PWD/ros2_ws/src/amr_navigation:$PYTHONPATH" \
  python3 -m experiments.classroom_prep.real_field.arrival_review "$PRIVATE/stop_error.csv"
```

지점과 접근 방향별 최근 3회 중 독립 바닥 실측 오차가 8cm 또는 0.10rad를 넘은 경우가 2회 이상이면 `review_aruco`로 표시한다. 같은 회차에 두 기준을 넘어도 한 번만 센다. 실패·기록 누락·중복은 보류하며 로봇 자체 추정으로 바닥 실측을 대신하지 않는다. 같은 날은 기록 순서를 따른다. 표식 설치와 실제 정렬은 D와 측정 결과 및 인계 편의성을 검토한 뒤 결정한다.
