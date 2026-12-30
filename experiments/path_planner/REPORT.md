# 연구 1 기술 선정 보고서 — 전역 경로 탐색 (A* vs Dijkstra)

> **상태:** 작성 중 (초안). 항목 순서는 `docs/reference/ORIGINAL_PROPOSAL.md` §12.4를 따른다.
> **담당:** B — 정지호. 측정한 내용만 쓴다. 측정하지 않은 항목은 "미정" 또는 "미측정"으로 둔다.
> **최종 선정(P-009):** 미정 (VERIFY). A↔D 통합은 우선 NavFn Dijkstra로 진행한다(§6). 최종 확정은 공식 지도와 D의 설정에서 주행까지 비교한 뒤 A가 한다.

## 1. 문제 상황

물류 미션에서 전역 플래너는 두 곳에 쓰인다. D의 주행이 따라갈 경로를 만들고, C가 방문 순서를 정할 때 쓰는 계획 경로 비용표를 만든다.
같은 지도에서 A*와 Dijkstra가 어떤 차이를 보이는지, 실제 물류 운행에는 어느 쪽이 적합한지 실험으로 정해야 한다 (기획서 §5 연구 질문).

## 2. 비교 후보 및 선정 이유

| 후보 | 구현 | 설정 |
| --- | --- | --- |
| A* | Nav2 Jazzy NavFn (`nav2_navfn_planner::NavfnPlanner`) | `use_astar: true` (`NavFnAStar`) |
| Dijkstra | 같은 플러그인 | `use_astar: false` (`NavFnDijkstra`) |

두 후보는 `use_astar` 외 설정이 모두 같다 ([`config/navfn_compare.yaml`](config/navfn_compare.yaml)). 선정 이유: **미정**.

**비교 범위:** 이 비교는 A*·Dijkstra 알고리즘 일반이 아니라 **Nav2 NavFn 플래너의 두 모드**를 비교한다.
NavFn은 정석 A*와 계산 방식이 다르므로, 결과를 "A* 알고리즘의 성능"으로 일반화하지 않는다.

### 2.1. 정석 A*와 NavFn의 차이

NavFn 내용은 Nav2 Jazzy 소스 기준이다:
[`navfn_planner.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_navfn_planner/src/navfn_planner.cpp),
[`navfn.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_navfn_planner/src/navfn.cpp).

| 항목 | 정석 A* | NavFn `use_astar: true` | NavFn `use_astar: false` |
| --- | --- | --- | --- |
| 계산하는 것 | 경로 하나 (칸마다 "어디서 왔는지"를 기록) | **포텐셜**: 로봇 출발 칸을 0으로 두고 퍼뜨린 각 칸까지의 누적 비용. Nav2가 출발점과 목표를 바꿔 넘기므로(`setStart(map_goal)`, `setGoal(map_start)`) 로봇 출발 칸이 기준이 된다 | 같음 |
| 칸 비용 | 이동 거리(또는 정한 간선 비용) | `COST_NEUTRAL + COST_FACTOR × costmap 값`. 장애물 근처(inflation)일수록 비싸다 | 같음 |
| 칸 값 갱신 | 이웃 칸 비용 + 간선 비용 | 이웃 두 칸의 값을 이차식으로 보간한다. 격자 방향에 덜 묶인 거리 값이 나온다 | 같음 |
| 탐색 순서 | 정확한 우선순위 큐. `f = g + h`가 가장 작은 칸부터 꺼낸다 | 임계값 구간 3개(`curP`·`nextP`·`overP`)를 쓰는 근사 순서. 같은 구간 안에서는 순서가 없고, 한 칸이 여러 번 갱신될 수 있다 | 같은 구간 방식. 포텐셜 값만으로 순서를 정한다 |
| 휴리스틱 | `h` = 목표까지 추정 거리 | 목표까지 직선거리 × `COST_NEUTRAL`. **구간 배치에만** 쓰고 저장하는 포텐셜에는 넣지 않는다 | 없음 |
| 멈추는 시점 | 목표 칸을 큐에서 **꺼낼 때**. 이 순간 비용이 최소로 확정된다 | 목표 칸에 **처음 값이 생길 때** | 목표 칸에 처음 값이 생길 때 (`calcNavFnDijkstra(..., true)`) |
| 경로 추출 | 부모 기록을 거꾸로 따라간다. 격자 칸을 잇는 지그재그 경로 | 목표에서 포텐셜 기울기를 따라 0.5칸씩 내려간다. 값이 없는 칸이 근처면 주변 8칸 중 가장 낮은 칸으로 이동한다 | 같음 |
| 최적성 | 휴리스틱이 실제 비용을 넘지 않으면 최소 비용 경로가 보장된다 | **보장되지 않는다**. 목표에 처음 닿은 순간의 포텐셜은 최소로 확정된 값이 아닐 수 있고, 주변에 값이 없는 칸이 많다 | 보장되지 않지만, 비용 순서로 고르게 퍼져서 목표에 닿을 때 더 싼 칸들의 값이 대부분 확정되어 있다 |
| 목표에 못 닿을 때 | 실패 | `tolerance`(이 설정에서 0.5 m) 사각형 안에서 값이 있는 칸 중 목표에 가장 가까운 칸으로 대신 계획한다 | 같음 |

- NavFn이 줄이는 것은 경로 **길이가 아니라 비용**이다(장애물 근처 비용 포함). 그래서 측정한 `planned_distance`가 짧다고 해서 더 최적인 것은 아니다.
- Nav2 안에서 정석에 가까운 A*는 Smac Planner 2D(정확한 우선순위 큐, 8방향 격자)다.
  이전 Humble 연구([`legacy_r1/experiments/r1/README.md`](legacy_r1/experiments/r1/README.md) §7.3)에서는 Smac 2D가 NavFn Dijkstra보다 먼 길로 돌지 않았다. Jazzy에서는 **[미확인]**이다.

## 3. 실험 환경과 통제 조건

통제 조건과 재현 명령은 [README "비교 조건"·"실행 방법"](README.md#비교-조건)에 있다.

| 항목 | 값 |
| --- | --- |
| 실행 모드 | SIM (planner-only): map_server + planner_server. Gazebo·AMCL·LiDAR는 쓰지 않았다 |
| 환경 | Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14, Python 3.12.3), Windows 11 + WSL2 |
| 지도 | `lecture_hall_real@4995e81c1fb1` — **[초안-팀합의필요]** 임시 지도 (legacy 강의실 복제 맵, D 공식 지도 전). R1-D 차단 지도는 같은 지도에 상자를 그린 사본: `lecture_hall_real+R1-D1@c254d94b7898`, `lecture_hall_real+R1-D2@07dc060afa8c` |
| 시나리오 | `lecture_hall_v1@81133c5442f3`: R1-A·R1-B·R1-C 정·역방향, FAIL-WALLED, FAIL-OFFMAP. `lecture_hall_v1_r1d@a663bec775cf`: R1-D1(복도 하나 차단 → 우회)·R1-D2(복도 셋 차단 → 실패) 정·역방향, 차단 전·후 |
| 설정 | `navfn_compare@b6b5e3a1039a` (두 실험 모두 같음) |

## 4. 측정 결과 및 그래프

실험마다의 목적·조건·관찰은 [`EXPERIMENT_LOG.md`](EXPERIMENT_LOG.md)에 있다. 이 절에는 보고에 쓰는 측정만 모은다.

| 실험 ID | 날짜 | 모드 | 반복 | 결과 |
| --- | --- | --- | --- | --- |
| `20261118T061956Z_SIM_lecture_hall_v1` | 2026-11-18 | SIM (planner-only) | 예열 1 + 30 | [summary.md](results/20261118T061956Z_SIM_lecture_hall_v1/summary.md), 요약표는 [README "측정 결과"](README.md#측정-결과--sim-planner-only) |
| `20261119T012513Z_SIM_lecture_hall_v1_r1d` | 2026-11-19 | SIM (planner-only) | 예열 1 + 30 | [summary.md](results/20261119T012513Z_SIM_lecture_hall_v1_r1d/summary.md), 요약표는 [README "R1-D 경로 차단"](README.md#측정-결과--r1-d-경로-차단-sim-planner-only) |
| `20261120T010411Z_SIM_lecture_hall_v1_r1d` | 2026-11-20 | SIM (planner-only), 시작 조건 수정 후 R1-D 재측정 | 예열 1 + 30 | [summary.md](results/20261120T010411Z_SIM_lecture_hall_v1_r1d/summary.md). 480/480 일치, `GOAL_REJECTED` 0건, 경로 길이는 위 R1-D 측정과 같다 |
| `20261228T054306Z_SIM_classroom_sim_r2_reference` | 2026-12-28 | SIM (planner-only), 공개 강의실 SIM 지도, D 실차 초안과 같은 플래너·costmap 값 | 예열 1 + 30 | [approach.md](results/20261228T054306Z_SIM_classroom_sim_r2_reference/approach.md). 1,200/1,200 성공 |
| `20261228T054335Z_SIM_classroom_sim_board_detour` | 2026-12-28 | 위와 같음, 보드 1장 | 예열 1 + 30 | [approach.md](results/20261228T054335Z_SIM_classroom_sim_board_detour/approach.md). 1,200/1,200 성공 |
| `20261228T054404Z_SIM_classroom_sim_board_wait` | 2026-12-28 | 위와 같음, 입구 보드 2장 | 예열 1 + 30 | [approach.md](results/20261228T054404Z_SIM_classroom_sim_board_wait/approach.md). 1,200/1,200 성공 |
| `20261229T031602Z_SIM_classroom_sim_r2_reference_box` | 2026-12-29 | SIM (planner-only), 경로 위 0.40 m 상자, 차단 전후 | 예열 1 + 30 | [approach.md](results/20261229T031602Z_SIM_classroom_sim_r2_reference_box/approach.md). 720/720 기대 일치 |
| `20261229T031657Z_SIM_classroom_sim_board_detour_box` | 2026-12-29 | 위와 같음, 보드 1장 | 예열 1 + 30 | [approach.md](results/20261229T031657Z_SIM_classroom_sim_board_detour_box/approach.md). 480/480 기대 일치 |
| `20261230T013037Z_SIM_classroom_sim_r2_reference_f75` | 2026-12-30 | SIM (planner-only), 모의 HOME과 정면 0.75 m 점 왕복 | 예열 1 + 30 | [approach.md](results/20261230T013037Z_SIM_classroom_sim_r2_reference_f75/approach.md). 120/120 성공 |
| `20261229T031715Z_SIM_classroom_sim_board_wait_box` | 2026-12-29 | 위와 같음, 입구 보드 2장 | 예열 1 + 30 | [approach.md](results/20261229T031715Z_SIM_classroom_sim_board_wait_box/approach.md). 720/720 기대 일치(성공 480, 기대한 실패 240) |

**R1-A~C, 도달 불가** (`20261118T061956Z`)

- 도달 가능한 6개 실행: 두 설정 모두 30/30 성공. 도달 불가 2개 실행: 두 설정 모두 0/30이고 Nav2 오류 코드가 기대와 일치했다.
- 경로 길이: R1-A 같음. R1-B는 A*가 정방향 0.10 m, 역방향 0.003 m 길었다. R1-C는 정방향에서 A*가 8.33 m(약 1.9배) 길었고, 역방향에서는 0.17 m 짧았다.
- 계획 시간 중앙값: 0.33~1.04 ms. 실행마다 어느 쪽이 빠른지 달랐다.

**R1-D 경로 차단** (`20261119T012513Z`). 같은 쌍을 차단 전 지도와 상자를 그린 지도에서 계획했다.

| 항목 | A* | Dijkstra |
| --- | --- | --- |
| 차단 전 경로가 상자 자리를 지남 (4개 실행) | 120/120 | 120/120 |
| R1-D1 차단 후 재생성 성공 (정·역) | 60/60, 상자 자리 통과 0 | 60/60, 상자 자리 통과 0 |
| R1-D1 차단 후 경로 길이 정방향 / 역방향 (m) | **12.0787** / 10.8343 | 10.935 / 10.8513 |
| R1-D1 차단 전 대비 증가 정방향 / 역방향 (m) | +5.38 / +4.25 | +4.25 / +4.28 |
| R1-D2 차단 후 (경로 없음) | 0/60, `NO_VALID_PATH` | 0/60, `NO_VALID_PATH` |
| 계획 시간 중앙값 범위 (성공 실행, ms) | 0.44~1.26 | 0.48~1.26 |

- 측정 480회가 모두 기대와 일치했다. 30회 반복의 경로 길이 표준편차는 모두 0.0이었다.
- 그래프: **미작성**.

**강의실 다섯 지점, 방향별 20구간** (`20261228T0543~0544Z`). 요약과 구간별 검토는 [`CLASSROOM_APPROACH.md`](CLASSROOM_APPROACH.md)에 있다.

- 3개 지도 60구간에서 두 설정 모두 30/30 성공했다(3,600회).
- 계획 거리는 52구간에서 5 cm 이내로 같았다. 나머지 8구간은 모두 A*가 길었고 최대 차이는 0.35 m(`board_detour` S1 → HOME)였다.
- 계획 시간 중앙값은 A* 0.10~0.39 ms, Dijkstra 0.12~0.33 ms였다.
- `board_detour`의 HOME ↔ S1에서 Dijkstra는 갈 때 보드 아래(3.32 m), 올 때 보드 위(2.97 m)로 돌았다. A*는 두 방향 모두 아래로 돌았다(3.55 m, 3.32 m).
- 구간 중간의 차체 여유(로봇 반경 0.22 m를 뺀 값) 최솟값은 `board_wait`의 G1 칸 입구에서 0.25~0.27 m였다.
- 경로 그림은 실험 폴더의 `paths_<구간>.svg`다.

**정차 방향 제안과 상자 우회** (`20261229T0316~0317Z`). 표와 검토는 [`DEMO_ROUTE_PREP.md`](DEMO_ROUTE_PREP.md)에 있다.

- Dijkstra 계획 경로의 도착 방향으로 지점별 yaw를 제안했다. S2·G1·G2는 도착 후 돌 각도의 최댓값이 58~173°에서 6~39°로 줄고, HOME·S1은 55~98°까지만 줄어든다.
- HOME 왕복 12개 중 11개는 목적지에서 도는 각도의 합이 yaw와 거의 무관하게 166~180°다.
- 0.40 m 상자를 둔 8쌍 중 6쌍은 두 설정 모두 30/30 우회 경로를 냈고, G1 칸 입구 가운데를 막은 2쌍은 두 설정 모두 0/30 `NO_VALID_PATH`였다.
- 차단 후 성공한 12구간 중 10구간에서 A*가 5 cm 넘게 길었고(최대 +1.07 m), Dijkstra가 길었던 구간은 1개(+0.15 m)였다. 열린 지도의 HOME ↔ S1에서는 A*의 차체 여유가 0.42~0.48 m로 Dijkstra(0.13~0.22 m)보다 넓었다.

**HOME ↔ S1 우회 방향과 첫 왕복 구간** (12월 30일, [`DEMO_ROUTE_PREP.md`](DEMO_ROUTE_PREP.md#home--s1-우회-방향이-다른-이유)).

- `board_detour`의 Dijkstra가 방향에 따라 다른 쪽으로 도는 것은 지도 비용 때문이 아니다. 다시 만든 비용 격자에서 아래쪽 경로의 비용 합은 4,629, 위쪽은 5,467이다. NavFn이 목표 칸에 값이 처음 닿으면 전파를 멈추고 그 상태에서 경로를 그리기 때문이다(§2.1).
- 모의 HOME의 정면 0.75 m 왕복은 두 설정이 같은 직선을 냈다(120/120). 전진 0.7527 m, 복귀 0.7914 m이고 계획 경로의 회전은 되돌아설 때와 HOME에서의 180° 두 번뿐이다.

## 5. 결과 차이와 실패 원인 분석

- **측정 결과:** R1-C 정방향에서 NavFn A* 경로가 17.57 m로 Dijkstra(9.24 m)보다 길었다. 30회 모두 같은 값이었다.
- **해석 (NavFn 소스 동작에 근거, §2.1):** A* 모드는 목표 쪽으로 치우쳐 퍼지다가 목표에 처음 닿으면 멈춘다. 그때의 포텐셜은 덜 완성되어 있고, 경로는 그 기울기를 따라 그려진다. 그래서 처음 닿은 우회로를 따라갈 수 있다.
  - 이것은 Jazzy 소스를 읽고 내린 해석이다. 이 측정에서 포텐셜 배열을 꺼내 직접 확인한 것은 아니다.
  - 이전 Humble 연구(legacy §7.3)도 같은 해석이었고, 결과의 경향도 같다.
- R1-C 역방향에서는 A*가 0.17 m 짧았다. §2.1대로 NavFn은 길이가 아니라 비용을 줄이므로, 이것이 A*가 더 좋다는 뜻은 아니다.
  장애물에 더 붙은 경로일 수 있으나 **[미확인]**이다. 장애물까지의 거리 같은 경로 품질 지표는 아직 기록하지 않았다.
- 도달 불가: 벽으로 막힌 목표는 `NO_VALID_PATH`, 지도 밖 목표는 `GOAL_OUTSIDE_MAP`으로 두 설정 모두 실패했다. 실패 응답에는 `planning_time`이 보고되지 않았다.
- **교차 검증에서 찾은 시작 경합 (A, PR #5 리뷰):** Ubuntu 24.04 ARM64(UTM)에서 두 실험이 480/480으로 재현됐고 평균 계획 경로 길이가 0.0001 m까지 같았다.
  다만 R1-D의 한 실행에서 `planner_server`가 `inactive`일 때 측정이 시작돼 88건(측정 80, 예열 8)이 `GOAL_REJECTED`로 기록됐다.
  원인은 측정 스크립트가 Action 서버 검색만 확인하고 lifecycle 활성화를 기다리지 않은 것이다. `active` 확인을 넣어 고쳤고(`bc3a0f0`), 고친 뒤에는 B와 A의 환경 모두에서 480/480, `GOAL_REJECTED` 0건이었다.
- **측정 결과 (R1-D1):** 차단 후 정방향에서 A* 경로가 12.08 m로 Dijkstra(10.94 m)보다 1.14 m 길었다. 역방향은 거의 같았다(A*가 0.017 m 짧음).
  R1-C 정방향과 같이 "한 방향에서만 A* 경로가 긴" 사례가 하나 더 나왔다. 원인은 R1-C와 같은 해석(부분 포텐셜 + 기울기 따라가기, 소스 동작 근거)으로 본다.
  이전 Humble 연구의 같은 쌍(A* 12.565 ± 0.265 / Dijkstra 10.942 m)과 경향이 같다.
- **R1-D2**: 경로가 없어지면 두 설정 모두 임의 경로 없이 `NO_VALID_PATH`로 실패했다. 계획 단계의 실패 처리는 두 설정이 같았다.
  주행 중 막힌 경우는 다르다. 이전 Humble 주행에서는 BT 복구가 costmap을 지우면서 180 s 안에 실패를 알리지 않았다(legacy §7.2).
  이것은 플래너가 아니라 BT·운용 쪽 문제이고 Jazzy에서는 **[미확인]**이다.
- 실패 응답의 시간: `planning_time`이 없어 `roundtrip_time`만 남는다. 그런데 `roundtrip_time`은 같은 실행 안에서 요청이 쌓일수록 커졌다
  (첫 실험 반복 0 → 30: 7.2 → 18.1 ms, R1-D 차단 전 묶음: 14.3 → 23.5 ms). 그래서 실패를 얼마나 빨리 알리는지는 이 측정으로 비교하지 않는다.

## 6. 최종 선정 기술

**최종 선정은 미정이다 (P-009 VERIFY).**

- **A↔D 통합에 쓸 전역 플래너 (2026-11-20, A의 결정):** NavFn Dijkstra — `nav2_navfn_planner::NavfnPlanner`, `use_astar: false` (Nav2 기본값).
- 이 PR의 측정에서는 두 설정의 경로 생성 성공률이 같았고, NavFn A*는 R1-C 정방향과 R1-D1 차단 후 정방향에서 더 먼 경로를 냈다(§4·§5).
- A가 든 주행 근거(임시 SIM에서 Dijkstra 50/50 도착, 복구 동작이 A*보다 적음)와 Smac Planner 2D 비교는 이 PR에 없고 후속 PR로 올린다.
- Smac Planner 2D는 후보로 남긴다. 최종 확정은 공식 지도와 D의 설정에서 주행까지 비교한 뒤 한다.

## 7. 선택 근거

**미정.** 선정에 더 필요한 근거:

- D의 공식 지도와 HOME·A~D 지점에서 방향별 쌍 측정 (경로 차단 포함)
- Gazebo Harmonic 주행 비교(주행 시간·실제 거리·복구 동작, 주행 중 차단 포함, D와 함께)
- 실차(REAL) 검증

## 8. 실제 시스템 적용 결과

**미적용.** D의 Nav2 배포 설정과 C의 비용표에는 아직 반영하지 않았다.

## 9. 한계 및 후속 개선 사항

| 한계 | 후속 |
| --- | --- |
| 임시 지도 한 곳, 정적 지도에서 계획만 비교 | 공식 지도 시나리오 추가 |
| R1-D는 정적 지도에 상자를 그려 계획만 비교했다. 주행 중 감지·재계획·BT 복구는 보지 않았다 | Gazebo 주행 비교에서 같은 상자 배치로 확인한다 (D 협업) |
| 계획 시간은 WSL2 + Docker 환경의 값이다 | 같은 세션 안에서만 비교한다. 실차 PC에서 다시 잰다 |
| `roundtrip_time`이 같은 실행 안에서 요청이 쌓일수록 커진다 | 알고리즘 비교에는 `planning_time`만 쓴다. C의 비용표 계산처럼 요청을 많이 보내는 경우에도 해당할 수 있어 C에 공유한다 |
| **알려진 제한 — lifecycle 확인의 제한 시간 경계:** 상태 조회 한 번은 최대 약 6 s(서비스 대기 1 s + 응답 대기 5 s)를 쓴다. 그래서 실제 대기가 `--server-timeout`보다 그만큼 길어질 수 있고, 제한 시간 직전에 보낸 조회의 `active` 응답이 제한 시간 뒤에 도착하면 그대로 측정을 시작한다. 응답 대기 5 s보다 늦게 온 응답은 버리고 다시 묻는다. 어느 경우에도 `active`를 확인하지 않고 측정하지는 않는다 | 경계 사례의 테스트는 추가하지 않았다. 느린 환경에서는 `--server-timeout`을 늘린다 |
| **알려진 제한 — 연속 실행:** 한 컨테이너에서 실행을 끝내자마자 다음 실행을 시작하면, 종료 중인 이전 스택이 남아 새 스택의 lifecycle 활성화가 실패할 수 있다(2026-11-23 확인에서 1회, 결과 폴더 없이 실패로 끝남) | 재현 명령대로 실행마다 컨테이너를 새로 띄운다 |
| 교차 실행은 1건(A의 Ubuntu 24.04 ARM64 UTM)이다 | 다른 팀원 환경(네이티브 Ubuntu)에서도 같은 명령으로 확인한다 |
| 주행 결과 없음 | Gazebo Harmonic 주행, 실차 검증 |
| NavFn 두 모드만 비교했다. 정석 A*와의 차이는 소스 분석뿐이다 (§2.1) | 정석에 가까운 A*인 Smac Planner 2D를 같은 조건으로 추가 비교할지 검토한다 |
| 경로 품질은 길이만 기록했다 | 장애물까지 최소 거리와 경로 매끄러움 지표를 추가한다 (legacy 연구가 쓴 지표) |
