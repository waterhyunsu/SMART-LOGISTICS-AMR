# 강의실 지도로 E 화면 띄우기 (시험 도구, MOCK)

VM에서 12/18~12/21 강의실 지도 화면을 확인할 때 쓴 도구다. **지도·지점 파일은 저장소에 없다** (비공개). 받은 지도를 `~/maps/classroom_20261218_r01/`에 두고 쓴다.

```
~/maps/classroom_20261218_r01/
  map.yaml · map.pgm      # A(윤현수)가 공유한 강의실 지도
  stops.json              # 화면 표시용 지점 좌표 {"stops": {"HOME": {"x":..,"y":..}, "S1": ...}}
  waypoints.json          # PC 관제 물류 지점 (config/waypoints.json 과 같은 형식)
```

지점 좌표는 **실측 전 임시값**이다. A·D가 실측 지점을 주면 그 값으로 바꾼다.

## 강의실 물류 시연용 연결 준비

- A는 [시연 설정](../../../ros2_ws/src/mission_manager/config/classroom_demo.yaml)을 별도 ROS 매개변수 파일로 사용한다. 두 칸을 감시하고 `/bag_slots`의 `std_msgs/msg/Int8MultiArray`를 구독한다. 1번·2번 칸 순서로 0은 빈 칸, 1은 적재, −1은 미확인이다. 도착 뒤 센서 상태와 휴대폰의 인계 확인이 모두 필요하다.
- E는 [지점 미리보기](demo_targets.py)의 `classroom_layout(files, revision)`으로 실측 지도와 지점 인계를 대조한다. `files`는 D의 `FieldFiles`이고 `revision`은 확정한 지도 버전이다. HOME은 복귀용이고 주문은 S1·S2에서 G1·G2로만 받는다. 웹의 `waypoints_file`과 `map_file`에는 같은 `files.waypoints`와 `files.map_yaml`을 사용한다.
- 목표는 키오스크 주문 → A의 계획·인계 판단 → `DispatchTicket` 순서로 준비한다. `preview_target(files, revision, ticket)`은 기존 목표와 지도 좌표를 대조한다. 실물 배선과 지점 좌표, 실제 목표 발송 연결은 미확인이다. 이 도구는 발송이나 승인을 하지 않는다.

## 실행 (저장소 루트)

```bash
export PYTHONPATH=ros2_ws/src/mission_manager:web_control:experiments/classroom_prep/operator
D=$(mktemp -d)
python3 web_control/tools/classroom/combined_mock_sensors.py --database $D/a.sqlite            # A 결합 MOCK + 강의실 지점 (18766), 센서는 /sensors 에서 직접
python3 web_control/tools/classroom/combined_web_classroom.py --database $D/e.sqlite           # E (8000), PC·휴대폰 같은 강의실 지도
```

- 화면: PC `http://localhost:8000/` · 휴대폰 `/handoff` (오른쪽 "무적재 이동 ›") · `/navigate` · 센서 흉내 `/sensors`
- `combined_mock_sensors.py` 선택:
  - `--auto` 센서 자동 변경 (도착 1.5초 뒤 가방이 저절로 들어감 — 자동 시험용. 적재 확인을 직접 볼 때는 빼고 `/sensors`에서 직접)
  - `--one-mission` 완료 뒤 새 운행 없음
  - `--a-stops` A 원래 지점(S1·HOME)
  - `--scenario arrive|hold|obstacle|not-ready|busy`
- 이 도구는 물류·무적재 로봇 위치를 0.2초마다 서로 맞춘다 (A 결합 MOCK은 두 위치가 따로라서). 실제 A는 위치를 하나로 내보내야 한다.
- `stale_unified.sh`: #56 통합 서버에서 "물류 진행 중 준비 신호 소실"을 재현하는 래퍼 (ROS 2 Jazzy 필요, A 코드 수정 없음).

## 시험 (`web_control/tests/browser/vm/`)

`~/maps`에 지도가 있어야 한다. 지도가 필요한 시험은 `NAV_MAP_FILE`이 없으면 `~/maps/classroom_20261218_r01/map.yaml`을 쓴다.

| 파일 | 내용 | ROS |
|---|---|---|
| `nav1218_z.py` | 화면 버튼만으로 운행·인계, 서버 재시작, A 끊김, 화면 크기, 목적지 여러 개 | 불필요 |
| `nav1218_extra.py` · `nav1218_more2.py` | 추가 사례 (X·Y) | 불필요 |
| `nav1218_here.py` · `nav1218_cargo.py` · `nav1218_sensor.py` · `nav1218_stops.py` · `nav1218_map.py` · `nav1218_room.py` | 현재 위치 이름 · 적재함 · 수동 센서·2회 운행 · 목적지 4개 · 지도 · PC·휴대폰 같은 지도 | 불필요 |
| `nav1221_handoff_btn.py` · `nav1221_onepose_check.py` | 인계 화면 "무적재 이동" 버튼 · 위치 하나 | 불필요 |
| `nav1221_manual.py` · `nav1221_extra.py` · `nav1221_stale.py` | #56 통합 서버 화면 확인 (V·X·준비 신호 소실) | Jazzy 필요 |
| `nav1228_alert.py` | A #73 미하역 알림 연결: 지정 칸 → 30초 직원 재알림 → 60초 관제 지원 → 하역 후 확인 대기, 잘못된 칸·센서 단절·응답 유실·A 끊김·재시작 (`fast_alert_a.py`로 A MOCK 알림 시계 10배) | 불필요 |
| `nav1218_ops.py` | 무적재 화면의 물류 운행·적재함 칸, 화면 크기 | 불필요 |
| `nav1228_gap.py` | 정지 원인·다른 작업 점유·적재로 이동 잠금·위치 미확인·전달 완료 안내 | 불필요 |
| `nav1228_more.py` · `nav1228_more2.py` | 끊김·재시작·동시 조작·머리줄 문구·화면 크기·무작위 조작 | 불필요 |
| `nav1228_mentor.py` | 휴대폰 인계 화면 짐 운반 주문 (접힘·현재 위치·연타·응답 유실·한도) | 불필요 |

실행 예: `python3 web_control/tests/browser/vm/nav1218_z.py /tmp/out/z` (인수는 파일 첫 줄 설명 참고).
