# E · 강의실 무적재 이동 화면 (`/navigate`) — A 결합 MOCK 연동

**E 강연주 · 2026-12-18 · 기준 main `67705d4`(#50·#51·#52 포함) · [docs/REAL_NAVIGATION_API.md](../docs/REAL_NAVIGATION_API.md) v1 · [A1_MOCK.md](../experiments/classroom_prep/operator/A1_MOCK.md)**

현재 위치 → S1 이동 요청, HOME 별도 요청, 명령 ID별 상태 확인, 취소. 브라우저 → **E FastAPI(`/api/nav/*`, `/api/mission/*`)** → **같은 A 서버**(`combined_mock.py`, 18766)의 `/v1/navigation/*`·`/v1/run` 등.
실차·ROS·Nav2·SIM 연결은 보류. 기존 관제(`/`)·현장 인계(`/handoff`)·주문·인계·재승인 동작은 그대로다.

## 실행 (A 가이드 그대로, 저장소 루트에서)

```bash
export PYTHONPATH=ros2_ws/src/mission_manager:web_control
D=$(mktemp -d)                      # A·E 모두 새 DB
python3 experiments/classroom_prep/operator/combined_mock.py --database $D/a.sqlite --scenario hold   # A 18766 (arrive·obstacle 도 가능)
python3 experiments/classroom_prep/operator/combined_web.py  --database $D/e.sqlite                   # E 8000 (다른 터미널)
# PC 관제 http://<PC>:8000/   ·   무적재 http://<PC>:8000/navigate (휴대폰 가로 780×360)
curl -s http://127.0.0.1:8000/api/nav/config   # backend a_http, a_url http://127.0.0.1:18766 이면 같은 A 에 연결됨
```

- 기본 물류 MOCK(`uvicorn app.main:app`, `RUN_MODE=MOCK`)은 함께 켜지 않는다.
- `NAV_MODE` 기본 `AUTO`: 물류 클라이언트가 HTTP(A)면 무적재도 **같은 주소**로 연결(`combined_web.py` 는 무적재 설정을 따로 넘기지 않음). 물류 주소가 없을 때만 `NAV_MODE=A`에서 `NAV_A_URL`을 사용한다. `RUN_MODE=SIM`에서는 무적재 경로를 잠그며 요청을 기록하거나 보내지 않는다. `MOCK` 이면 E 내장 MOCK(단독 화면 시험용, `RUN_MODE=MOCK uvicorn ...`). 그 밖의 값은 화면 잠금.
- `NAV_TIMEOUT`(기본 3초): 넘으면 503 `unconfirmed/result_unknown`, 같은 ID 로 조회.
- 결합 시험: `python3 web_control/tests/browser/combined_scenarios.py <캡처 폴더>` (A·E 를 임의 포트·새 DB 로 매번 띄움).
- 추가 시험: `python3 web_control/tests/browser/combined_more.py <캡처 폴더> [m1 m2 …]` — E↔A 사이에 시험용 중계기(`lossy_proxy.py`)를 넣어 응답 유실·지연·A 불통을 만든다.

## #56 통합 MOCK 연결 (12/21 요청, 기준 `a93123f`)

A 서버는 **하나만** 띄운다 (`run_unified_mock.sh` 또는 `combined_mock.py`, 같이 켜지 않음). E 는 `combined_web.py` 그대로 — 물류·무적재 모두 같은 A 주소(18766). 브라우저는 E 만 호출.

```bash
# VM (Ubuntu 24.04 · ROS 2 Jazzy · ros2_ws 빌드 필요) — A+D+가짜 Nav2
A_DB="$(mktemp -d)/a.sqlite"; bash experiments/classroom_prep/dispatch/run_unified_mock.sh "$A_DB" arrive   # hold · lost-result
export PYTHONPATH=ros2_ws/src/mission_manager:web_control
python3 experiments/classroom_prep/operator/combined_web.py --database "$(mktemp -d)/e.sqlite"
# 시나리오 자동 확인 (A·E 를 직접 띄움, 18766 이 비어 있어야 함)
python3 web_control/tests/browser/unified_scenarios.py --server unified --out ~/nav1221_shots
# ROS 없는 환경: --server combined (lost-result 는 A 재시작 REVIEW 로 대신)
```

| 요청 항목 | E 동작 |
|---|---|
| 1 같은 A·세 필드 | `/api/nav/config` backend `a_http`, 이동은 최신 context 의 `map_revision`·`waypoint_id`·`command_id` 세 필드만 |
| 2 S1 → 별도 HOME | S1 `ARRIVED` 뒤 자동 HOME 없음. HOME 은 새 ID. 물류·이동 한쪽만 (화면 잠금 + A `owner_busy`), 주문 등록은 점유 아님 |
| 3 취소 | 최신 context 의 `active_command_id` 가 내 ID 이고 `can_cancel=true` 일 때만 버튼. 누르면 바로 잠금(두 번 눌러도 한 번). `CANCELING` 은 같은 ID 조회, `CANCELED` 뒤 휴대폰·PC "재승인 대기" |
| 4 결과 유실 | 좌표가 지점 근처여도 결과가 확정 안 된 명령(진행 중·REVIEW·결과 미확인)이 있으면 지점에 있다고 표시하지 않음. `REVIEW` 는 기존 ID 조회 + 새 실행·이동 잠금, PC "관제 확인 대기 (REVIEW)". 재전송·새 ID 없음. E 자체 타이머로 도착·실패 확정 안 함 |
| 5 재시작 | `/v1/state` `recovery_required=true` + 주문·목표·`robot` 없음 → PC·인계·무적재 화면 모두 "로봇 위치 미확인"(HOME 가정 없음), 실행·새 인계·이동 잠금, "저절로 풀리지 않음" 안내 |

- **강의실 지도로 띄우기·VM 시험:** `tools/classroom/README.md` — 지도는 `~/maps/classroom_20261218_r01/`(저장소 밖)에 두고 `combined_mock_sensors.py`(A 결합 MOCK + 강의실 지점 S1·S2·G1·G2·HOME, 위치 하나로) · `combined_web_classroom.py`(E, PC·휴대폰 같은 지도). 12/18~12/21 VM 시험 스크립트는 `tests/browser/vm/`.
- 강의실 지도·지점은 **비공개 자료라 저장소에 넣지 않았다.** 무적재 화면 배경 지도는 `NAV_MAP_FILE=~/maps/classroom_20261218_r01/map.yaml` 처럼 로컬 경로를 줄 때만 표시(지점 표시 좌표는 같은 폴더 `stops.json`, 없으면 지점 마커 없음). 실측 좌표는 A·D 가 정한다.

## 12/24 A 검토 반영 (PR #62 서버 규칙, 수정안 기준 `1bc7020`)

| # | 문제 (A 재현) | 원인 | 해결 |
|---|---|---|---|
| ① | 적재로 E 가 거절(`cargo_on_board`)한 뒤 짐을 빼도 이동 잠금 유지 | E 가 A 로 보내기 전에 거절한 요청도 화면이 "A 영수증 대기"로 남김 | `nav_logic.js`: 제출 409 `cargo_on_board`·`cargo_unknown` 이고 영수증이 없으면 확정 거절로 끝냄 → 빈 칸이 되면 새 요청 가능 |
| ② | 적재 미확인(`cargo_unknown`) 거절 뒤 정상 복구해도 잠금 유지 | ①과 같음 | ①과 같음. 전달 여부가 불분명한 요청(응답 유실·503)은 계속 잠금 |
| ③ | 요약 조회는 성공, 상세(context) 조회 실패 중 버튼이 다시 켜짐 | context 실패 응답이 http 없음(연결 실패)일 때 이전 context 를 그대로 둠 | `navigate.js`: context 를 못 받으면 항상 context 를 비우고 다시 그림 → 조작 잠금. 잠깐 실패해도 고른 목적지는 유지 |
| ④ | E DB 가 바뀌거나 첫 조회 실패 시 미확정 명령 ID 유실 | 새 E DB(`store_id`)면 휴대폰 저장 요청을 버리던 동작 | 끝나지 않은 ID 는 보존하고 같은 ID 로 조회만 (자동 재전송·새 ID 없음). 끝난 기록·도착 기억만 지움 |
| ⑤ | 서버 재시작 후 과거 도착 기록이 현재 위치로 표시 | 도착을 처음 본 순간의 좌표를 기억해 재시작 뒤에도 썼음 | `navigation.py`: 같은 지도(`NAV_MAP_FILE` 버전 = A 지도 버전)에 등록된 지점 0.30 m 안일 때만 도착 공유 (표시용, 도착 판정 아님). 화면의 현재 위치는 #71 기준(최신 지도 위 관측 위치)을 따름 |

#62 규칙 반영:
- `recovery_reason`(restart·readiness_lost·result_timeout·review_required)이 있으면 PC 안내에 "원인(A)"로 그대로 표시. A 가 재시작하면서 주문·위치 기록까지 잃었을 때만 "A 재시작 · 위치 미확인" 화면 (실제 A 는 재시작해도 주문을 보존하므로 원인만 표시).
- 같은 지점 재요청·적재 중 요청은 A 도 409 `not_ready` — E 는 화면에서 먼저 막고, A 가 이미 막고 있으면 A 판정을 그대로 전달.
- 복구 대기 중 주문은 A 409 `recovery_pending` → E 요청 기록 "A 복구 대기" (A 주문 표에는 안 들어감).

시험 중 찾아 같이 고친 E 화면 문제:
- 상세 조회가 잠깐 실패하면 고른 목적지가 풀리던 것 → 유지.
- 물류 운행 없이 다른 작업이 점유(`owner_busy`)할 때 "물류 운행 중"·"물류 운행 없음"이 함께 뜨고 인계 화면 버튼이 보이던 것 → "다른 작업이 기체 사용 중"으로 구분, 버튼 숨김.
- 적재(실림·미확인) 때문에 A 가 `not_ready` 로 막을 때 일반 "출발 준비 전"만 뜨던 것 → 적재 안내로 구체화.
- 인계 화면 머리줄이 주문 등록·실행 전에도 "진행 중인 주문 없음" → "주문 n건 · 관제 실행 전".
- PC 지도 아래 문구: A 가 위치를 주다가 잠시 빼면(결과 확인 중 등) "실제 위치 미연동" → "로봇 위치 미확인".

## 점유 잠금 (A1_MOCK.md 2·5절 반영)

| 상황 | E 화면 (화면 잠금) | 버튼을 우회한 직접 API (A 판정) |
|---|---|---|
| 무적재 이동 중 | PC "미션 실행 요청" 잠금 + "무적재 이동 중 (ID…) — 끝날 때까지 미션 실행 잠금" | `/api/mission/run` → **HTTP 200 `outcome=rejected, reason=owner_busy`** → PC 에 "미션 실행 거부 (A): …" 표시, 상태 재조회, 자동 재실행 없음 |
| 무적재 취소·실패 뒤 A 확인 전 | PC 잠금 "취소·실패로 끝나 A 확인 전" | 물류 `owner_busy`, 새 무적재 409 `not_ready` |
| 무적재 결과 모름(503)·접수 전 404 | PC 잠금 "결과 확인 중", `/navigate` 는 다른 화면에서 열어도 그 ID 를 이어서 조회 | 404 만으로 재송신·잠금 해제 안 함. 관제 안내 |
| A 재시작 → REVIEW | PC·모바일 잠금 "관제 확인을 기다리고 있어요" | 물류 `owner_busy`, 새 무적재 409 `not_ready` |
| 물류 실행 중 (운행·인계 대기·HOME 복귀) | `/navigate` 이동 버튼 잠금 "물류 미션이 기체 사용 중" | 무적재 **409 `owner_busy`** → 거절로 기록, 재송신 없음 |
| 주문 등록만 | 잠금 없음 | 점유 없음 |

- PC 잠금은 E 요약(`/api/state` 의 `nav`: A context 의 활성 ID + E 가 보낸 명령 중 결과 미확정)을 1초마다 갱신해 판단한다. 최종 판단은 항상 A.
- 가이드 A-5·6: 접수가 불분명한 404 에서 **"같은 요청 다시 보내기" 버튼을 없앴다.** 브라우저는 같은 ID 조회만 하고 새 ID 를 만들지 않는다.

## 구성

| 파일 | 내용 |
|---|---|
| `app/navigation_mock.py` | A 쪽 MOCK. 네 경로의 HTTP 상태·본문을 v1 그대로 (context · commands · commands/{id} · cancel). 판정은 `operator_mock.py` 규칙 + revision·취소·retired·오류 코드 |
| `app/navigation.py` | A HTTP 클라이언트(`HttpNavigationClient`)·`NAV_MODE=AUTO` 연결, PC 잠금 요약(`nav_refresh`, `/api/nav/summary`), E 경로 `/api/nav/config·context·commands·commands/{id}·cancel·history`, 진행자 `/api/nav/mock/*`, 예제 변환 `examples_v1()`. **보내기 전** SQLite `nav_commands`에 ID 저장, 요청은 세 필드만 전달, A 응답의 HTTP 상태·본문을 그대로 전달 |
| `static/nav_logic.js` | 화면 판단 규칙 (ID별·revision·잠금·취소 조건·context 순서) |
| `static/navigate.html·css·js` | 화면 |
| `tests/test_navigation.py` | pytest 18개 (계약·E 경로·예제 13건 변환·재실행) |
| `tests/browser/nav_logic_test.js` · `nav_scenarios.py` | 규칙 28개 (node) · E 내장 MOCK 브라우저 시나리오 48개 |
| `tests/browser/combined_more.py`·`lossy_proxy.py` | **추가 결합 시나리오 50개** (응답 유실·지연·연타·두 휴대폰·E 재시작·장애물·입력 오류·A 불통·화면 크기·HOME 왕복) |
| `tests/browser/combined_scenarios.py` | **A `combined_mock.py` + `combined_web.py` 결합 시나리오 34개** (무적재 먼저·물류 먼저·동시·REVIEW·응답 유실, PC 1440×900·모바일 780×360 캡처, 응답 `responses.json`) |
| `static/app.js`·`index.html` | PC 미션 실행 잠금·`owner_busy` 거절 표시·`/navigate` 링크 |

## 화면 규칙 (문서 → 구현)

| 문서 | 화면 |
|---|---|
| 출발 좌표 입력 없음, 현재 위치 표시 | A `current_pose` 좌표 표시. `null`이면 "위치 미확인" + 새 이동 잠금 |
| 지점은 응답의 `waypoints`만 | A가 준 지점만 버튼, HOME은 별도 버튼(새 ID). 지도 버전이 바뀌면 선택 지움 |
| 위치 미확인·다른 작업 점유·연결 끊김·모드 불일치 → 잠금 | 잠금 사유를 한 줄로 표시 (준비 전 / 다른 작업 / 관제 확인 대기 / 위치 미확인 / 연결 끊김 / 응답 모드 ≠ 화면 모드) |
| 사용자 조작 하나에 ID 하나, 전송 전 저장 | 브라우저가 32자리 16진수 ID 생성 → 브라우저 저장 + E SQLite 저장 → 전송. 누른 즉시 잠금 |
| 접수 ≠ 이동 ≠ 도착 | ACCEPTED "이동 접수됨 — 출발·도착 아님" / NAVIGATING "이동 중" / ARRIVED "도착" |
| 낮은 revision 무시, 같은 revision 다른 내용·UUID 바뀜 → 잠금 | 그대로. "A 결과를 확인해야 해요" + 관제 안내 |
| 응답 유실 → 원래 ID부터 조회, 404·연결 복구로 부재 추정 금지 | 503 → "결과 미확인", 같은 ID 조회. 접수 전 404 → "A 기록 확인 안 됨"(재송신 버튼 없음, 같은 ID 조회만, 관제 안내). 접수 뒤 404 → "A가 찾지 못함", 잠금 |
| `active_command_id`·복원 ID 각각 조회, 덮어쓰기 금지 | 내 명령과 A 활성 명령(다른 단말)을 따로 조회. 다른 단말 명령은 "(다른 단말 요청)"으로 표시 |
| 취소는 그 명령의 `can_cancel` 참일 때만, 비상정지 아님 | "이동 취소" 버튼은 활성 명령·`can_cancel=true`일 때만. 누르면 잠금, CANCELING "실제 정지는 아직 확정 아님" |
| REVIEW 자동 출발 금지, CLOSED_UNCONFIRMED 도착 아님 | "관제 확인을 기다리고 있어요", 버튼 잠금 / "결과 미확인으로 종결 — 도착으로 보지 않음" |
| `retired_command` | "이 요청은 종결됐어요 — 이 요청으로는 출발하지 않음" |
| 물류 미션과 동시 점유 금지 | 위 "점유 잠금" 표 |

## 확인한 결과 (Claude 작업 환경 · MOCK · 실차·ROS·Nav2·SIM 미확인)

| 시험 | 결과 |
|---|---|
| `python3 web_control/tests/browser/combined_scenarios.py` (A 결합 MOCK + E, 브라우저) | **34/34** |
| `python3 web_control/tests/browser/combined_more.py` (중계기로 유실·지연·불통) | **50/50** |
| `python3 web_control/tests/browser/unified_scenarios.py --server combined` (12/21 항목 1~5) | **44 PASS · 1 SKIP** (U3-2 can_cancel=false 구간은 결합 MOCK 에 없음) |
| `tests/browser/vm/` 강의실 지도 시험 (12/22, ~/maps 지도) | z 17/17 · extra 59/59 · more2 18/18 · here 7/7 · cargo 13/13 · sensor 14/14 · stops 8/8 · map 14/14 · ops 4/4 · room 6/6 · manual 12/12 · 인계 버튼 9/9 · 위치 하나 3/3 (`nav1221_manual·extra·stale` 은 Jazzy 필요 — 12/21 VM 통과) |
| 같은 시험 `--server unified` (#56 통합 서버, VM Ubuntu 24.04·Jazzy, 12/21) | **45 PASS · 0 FAIL · 0 SKIP** (여러 회 반복 동일) · A `run_mock.sh --with-web` 22 passed |
| (12/18, `67705d4`) A 시험 | 23 passed |
| `python3 -m pytest -q` (web_control 전체) | **181 passed, 1 skipped** |
| `pytest -q experiments/classroom_prep/operator` (A, `a93123f`) | **27 passed** |
| `node tests/browser/nav_logic_test.js` | **28/28** |
| `python3 tests/browser/nav_scenarios.py` (E 내장 MOCK) | **48/48** |

결합 시나리오 34개: ① 무적재 먼저 — 주문만으로 점유 없음 / PC 버튼 잠금 / 직접 실행 200 `rejected·owner_busy` / 강제 클릭도 "거부 (A)" / 취소 → CANCELED → A 확인 전 잠금, 물류 `owner_busy`, 새 이동 409 `not_ready` ② 물류 먼저 — 모바일 780×360 이동 버튼 잠금 / 직접 무적재 409 `owner_busy`(기록 409, 재송신 없음) / 인계 대기·HOME 복귀 중 409 / 물류 완료 뒤 새 무적재 200 → ARRIVED ③ 동시 — 두 화면 동시 클릭 1건만 시작, API 동시 요청 3회 모두 하나만 수락·다른 쪽 `owner_busy` ④ A 재시작 → 같은 ID REVIEW, PC·모바일 잠금, 물류·새 이동 거절 ⑤ A 불통 중 요청 503 → PC 잠금 → A 기동 뒤 같은 ID 404 → 재송신 없음(접수 1회)·잠금 유지·모바일 재송신 버튼 없음

브라우저 시나리오 48개: 진입·위치 좌표·허용 지점·준비 전 잠금 / 중복 클릭 4번 → 접수 1건 / 접수→이동 중→오래된 UUID 무시→도착(r3) / HOME 새 ID / 장애물 대기·해소 / 취소 중복 → CANCELING → 취소 확정 → 새 준비 필요 / **취소·도착 경합 → 도착** / `can_cancel=false` → 버튼 없음 / **A 재시작 → REVIEW, 늦은 도착 무시 → 종결 → 위치 미확인 잠금** / 응답 유실 → 같은 ID 1건 / **5초 지연(E 3초 초과) → 결과 미확인 → 같은 ID로 접수 1건** / A 불통 중 도착 → 복구 뒤 도착 / A에 안 닿은 요청 → 404 → 미접수 종결 → 새 이동 가능 / 지도 버전 변경 / 응답 모드 REAL ≠ MOCK 잠금 / 물류 미션 점유 잠금 / **PC(다른 단말)에서 휴대폰 명령을 따로 조회·취소** / 새로고침 → 같은 ID / 6개 화면 크기(780×360·780×300·740×340·세로·1440×900·1280×720) 넘침 없음 / **예제 13건 화면 적용, 8 뒤 7 → 도착 유지, A05 뒤 A03 → A05 유지** / JS 오류 0

예제 13건 v1 변환(`examples_v1()`): 거절 → 409 `conflict`(422 `invalid_input`), 영수증 → `revision`(명령별 1부터, 상태가 바뀔 때만). 같은 순서를 MOCK 계약으로 다시 실행해 HTTP 상태·상태·revision이 같음 (UUID 제외).

캡처는 저장소에 넣지 않음 — `python3 tests/browser/nav_scenarios.py` 를 돌리면 `tests/browser/shots/` 에 생김: `01_not_ready` `02_ready` `03_accepted` `04_navigating` `05_arrived` `06_obstacle` `07_canceling` `08_review` `09_closed_pose_unknown` `10_unconfirmed_after` `11_not_found` `12_mode_mismatch` `13_logistics_busy` `14_pc_other_device` `15_pc_arrived` `ex03` `ex08` `ex12`

추가 시나리오 50개 (`combined_more.py`): M1 무적재 접수 응답 유실 → A 접수 ID = 화면 ID, 같은 ID 조회로 이동 중, A 접수 1회, PC 잠금·물류 `owner_busy` / M2 물류 실행 응답 유실(E 504) → "결과를 받지 못했습니다 — A 상태 재조회", A 실행 중 확인, 무적재 409 `owner_busy`, A 실행 요청 1회 / M3 A 2초 지연 중 이동 연타 5번 → 접수 1회, 도착 뒤 PC 열림, 실행 연타 5번 → A 1회, 무적재 완료 → 물류 accepted / M4 취소 응답 유실 → 같은 ID 조회로 CANCELED, 취소 1회 / M5 두 휴대폰: 다른 단말 표시·잠금·409, 두 번째에서 취소 → 첫 번째 반영 / M6 E 재시작(새 E DB) → 같은 ID 이동 중, PC 잠금, `owner_busy` / M7 장애물 대기 중 물류 `owner_busy`·취소 → CANCELED → PC 잠금, 새 모바일도 "이전 이동 취소·실패 — A 확인 전" / M8 무적재 중 주문 등록 201·실행 거절 / M9 같은 ID 같은 내용 → 같은 영수증, 다른 내용 409 `command_id_conflict`, 지도 다름 409 `unknown_stop_or_map`, 잘못된 ID·추가 필드 422, 없는 ID 404 / M10 물류 중 A 불통 → 모바일 "A 응답 없음" 잠금, 직접 요청 503, 복구 뒤 404 → 잠금 유지·재송신 없음 / M11 잠금 문구 포함 5개 화면 크기 넘침 없음 / M12 S1 → HOME 왕복 → 물류 실행·완료 → 모바일 다시 열림

## 남은 문제

**12/21 VM 통합 서버에서 본 것·A 확인 필요**
- 물류(`/v1/state` robot)와 무적재(context `current_pose`)가 로봇 위치를 따로 낸다 → PC 지도와 휴대폰 위치가 다를 수 있음. 실제 A 는 하나로 내보내야 함.
- 통합 서버 지점은 SIM 지도의 `S1`·`HOME` 뿐 — 강의실 지도·실측 지점이 들어오면 E 는 context 그대로 표시.
- `recovery_required` 원인(재시작·준비 신호 끊김·결과 유실) 필드가 없어 E 는 원인을 단정하지 않고 "저절로 풀리지 않을 수 있음"으로 안내.
- 이미 S1 에 있을 때 S1 요청을 A 는 200 으로 받음(E 화면은 막음). hold 30초 뒤 REVIEW 후 취소 불가(`cancel_unavailable`). 다른 기기가 보낸 이동을 다른 휴대폰에서 취소 가능 — 의도 확인.

1. **취소·실패 뒤 잠금 해제:** A 결합 MOCK 은 CANCELED·FAILED 뒤 `confirm_idle`(오프라인 CLI)로만 슬롯을 연다. 수업 중 화면에서 풀 방법(관제 승인 경로)이 없어 E 는 잠금만 표시한다.
2. **접수 전 404 가 남는 경우:** A 가 `retired_command` 로 종결하기 전까지 PC·모바일이 계속 잠긴다(가이드대로). A 쪽 종결 절차·담당 확인 필요.
3. **A 재시작 시 물류 미션:** 결합 MOCK 의 물류는 메모리라 재시작하면 미션 ID 가 바뀐다(E 는 이전 ID 로 실행하면 `mission_id_conflict`). 실차 A 와 다를 수 있음.
4. **동시 요청 승자:** 실행마다 다르다(앞선 실행은 API 동시 3회 모두 물류, 마지막 실행은 3회 모두 무적재). 어느 쪽이든 하나만 수락되고 다른 쪽은 `owner_busy`. 두 화면 동시 클릭은 1회만 확인.
5. **E 재시작:** `combined_web.py` 는 새 E DB 만 받는다. A 활성 명령은 A context 로 다시 잠기지만, 재시작 전 E 가 결과를 모르던 요청(응답 유실·404)의 잠금은 새 DB 에 없어 PC 쪽에서 사라진다(화면 브라우저 저장분은 남음).
6. **PC 관제 화면 세로 360px:** 주문 표가 가로로 넘친다. 이번 변경 전부터 있던 것(PC 화면은 가로 기준).
7. 실차·ROS·Nav2·SIM·S24 실기기 미확인.
