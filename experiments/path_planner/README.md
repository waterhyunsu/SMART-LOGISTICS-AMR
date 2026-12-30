# experiments/path_planner — 전역 경로 탐색 비교 (B · 정지호)

> 연구 1: 동일한 지도·Costmap·출발/목표에서 Nav2 NavFn의 A*(`use_astar: true`)와 Dijkstra(`use_astar: false`)를 비교해 플래너 선정 근거를 제공한다.
> 위치 근거: ADR-015 ("B 실험은 `experiments/path_planner/`"). B 전용 ROS2 패키지는 만들지 않는다 (ADR-003, `docs/ARCHITECTURE.md` §5).

## 현재 상태

| 항목 | 상태 |
| --- | --- |
| B 가이드 첫 번째 기능: 재현 가능한 비교 조건 | 구현함. 고정 출발/목표 쌍, 실패 사례, 설정 쌍, 실행 스크립트, 결과 기록 |
| MOCK | `tests/` 116개 통과 (가짜 플래너, 경로 차단·lifecycle 대기·입력 검증 포함, 접근 방향 검토 21개, 정차 방향 제안·상자 시나리오 15개) |
| SIM (planner-only) | Jazzy Docker에서 측정: R1-A~C·도달 불가 [`results/20261118T061956Z_SIM_lecture_hall_v1`](results/20261118T061956Z_SIM_lecture_hall_v1/summary.md), R1-D 경로 차단 [`results/20261119T012513Z_SIM_lecture_hall_v1_r1d`](results/20261119T012513Z_SIM_lecture_hall_v1_r1d/summary.md), 시작 조건을 고친 뒤의 R1-D 재측정 [`results/20261120T010411Z_SIM_lecture_hall_v1_r1d`](results/20261120T010411Z_SIM_lecture_hall_v1_r1d/summary.md). A가 Ubuntu 24.04 ARM64(UTM)에서 교차 실행해 같은 결과를 재현했다 |
| 강의실 접근 방향 검토 | 공개 강의실 SIM 지도 3종에서 측정(2026-12-28): [`CLASSROOM_APPROACH.md`](CLASSROOM_APPROACH.md). 실측 지도·지점은 A가 대조한 묶음을 받은 뒤 저장소 밖에서 잰다 |
| 시연 경로 준비 | 정차 방향(yaw) 제안과 상자 우회 비교(2026-12-29, 공개 SIM): [`DEMO_ROUTE_PREP.md`](DEMO_ROUTE_PREP.md). 실측본은 `scripts/reverify.sh` 한 번으로 저장소 밖에서 다시 잰다 |
| SIM (Gazebo 주행) / REAL | 미측정 |
| 지도 | **[초안-팀합의필요]** legacy 강의실 복제 맵을 임시로 사용. D의 공식 지도·HOME·A~D 지점(P-014) 확정 전 |
| 전역 플래너 최종 선정 (P-009) | VERIFY. A↔D 통합은 우선 NavFn Dijkstra(`use_astar: false`)로 진행한다(2026-11-20, A). 최종 확정은 공식 지도와 D의 설정에서 주행까지 비교한 뒤다 |
| 이전 연구 (Humble) | [`legacy_r1/`](legacy_r1/README.md): 참고 자료, Jazzy에서는 [미확인] |

## 구성

| 경로 | 내용 |
| --- | --- |
| [`REPORT.md`](REPORT.md) | 기술 선정 보고서 (기획서 §12.4 양식, 작성 중) |
| [`EXPERIMENT_LOG.md`](EXPERIMENT_LOG.md) | 날짜순 실험 기록: 실험마다 목적, 바꾼 조건, 관찰, 문제와 원인 |
| [`CLASSROOM_APPROACH.md`](CLASSROOM_APPROACH.md) | 강의실 다섯 지점의 방향별 경로 검토: 성공률, 계획 거리, 계획 시간, 최소 여유, 마지막 접근 방향과 D 전달 제안, 실측본 측정 절차 |
| [`DEMO_ROUTE_PREP.md`](DEMO_ROUTE_PREP.md) | 지점별 정차 방향 제안, HOME 왕복에서 도는 각도, 경로 위 상자의 우회 가능 여부, HOME ↔ S1 우회 방향이 다른 이유, 첫 왕복(F75)과 다섯 지점 시연의 구분, 실측본 재검증 명령 |
| [`config/navfn_compare.yaml`](config/navfn_compare.yaml) | planner_server 하나에 NavFn 두 개(`NavFnAStar`, `NavFnDijkstra`). `use_astar`만 다르고 같은 global costmap을 쓴다 |
| [`config/navfn_compare_real_draft.yaml`](config/navfn_compare_real_draft.yaml) | D의 실차 설정 초안과 같은 플래너·costmap 값(`tolerance` 0.0, `allow_unknown` false, inflation 0.70 m)에서 `use_astar`만 다르게 둔 비교 설정 |
| [`scenarios/lecture_hall_v1.yaml`](scenarios/lecture_hall_v1.yaml) | 고정 지점과 쌍: R1-A 개방, R1-B 장애물 우회, R1-C 좁은 통로(각각 정·역방향), FAIL-WALLED(벽으로 막힌 영역), FAIL-OFFMAP(지도 밖 목표) |
| [`scenarios/lecture_hall_v1_r1d.yaml`](scenarios/lecture_hall_v1_r1d.yaml) | R1-D 경로 차단: R1-D1 복도 하나를 막아 우회 경로 재생성, R1-D2 복도 셋을 모두 막아 실패 처리(각각 정·역방향, 차단 전·후) |
| `scenarios/classroom_sim_<지도>.yaml` | 공개 강의실 SIM 지도 3종(`r2_reference`, `board_detour`, `board_wait`)의 모의 지점 HOME·S1·S2·G1·G2, 방향별 20구간 **[초안-팀합의필요]** |
| [`scenarios/classroom_sim_r2_reference_f75.yaml`](scenarios/classroom_sim_r2_reference_f75.yaml) | 공개 SIM 지도에서 모의 HOME과 그 정면 0.75 m 점(F75)의 왕복. 첫 왕복 검토용 **[초안-팀합의필요]** |
| `scenarios/classroom_sim_<지도>_box.yaml` | 같은 지도·지점에서 경로 위에 0.40 m 상자를 둔 쌍(차단 전후). 우회 가능 6쌍, 경로 없음 2쌍 **[초안-팀합의필요]** |
| [`launch/planner_bench.launch.py`](launch/planner_bench.launch.py) | planner-only 스택: map_server + planner_server + lifecycle_manager + 정적 TF `map → base_footprint` |
| [`scripts/run_compare.py`](scripts/run_compare.py) | `ComputePathToPose`(`start` + `use_start: true`, `planner_id`)로 같은 쌍을 두 설정에서 반복 실행하고 결과를 기록 |
| [`scripts/bench_core.py`](scripts/bench_core.py) | ROS 없는 핵심 로직: 시나리오·설정 검증, 버전 해시, 경로 길이, 시행 반복, CSV/JSON 기록 |
| [`scripts/approach_report.py`](scripts/approach_report.py) | 측정 결과 폴더와 지도 파일로 구간·설정별 표(`approach.md`·`approach.csv`), 지점 주변 여유(`goal_sides.csv`), 경로 그림(`--svg`)을 만든다. ROS 불필요 |
| [`scripts/approach_core.py`](scripts/approach_core.py) | ROS 없는 경로 기하: 점유 칸까지 거리, 마지막 접근 방향, 지점 주변 여유, 반환 경로 기록 |
| [`scripts/yaw_proposal.py`](scripts/yaw_proposal.py) | 결과 폴더의 계획 경로에서 지점별 정차 방향 제안(`yaw_proposal.md`)과 왕복 회전 각도를 만든다. ROS 불필요 |
| [`scripts/path_cost.py`](scripts/path_cost.py) | 지도 파일에서 NavFn 비용 격자를 다시 만들어 한 쌍의 방향별 기록 경로에 비용 합을 낸다. 두 방향이 다른 쪽으로 돌 때 어느 쪽이 비용이 낮은지 본다. ROS 불필요 |
| [`scripts/reverify.sh`](scripts/reverify.sh) | 넘겨받은 시나리오 하나로 측정 → 접근 방향 표 → 정차 방향 제안까지 실행. 출력 폴더가 저장소 안이면 거부한다 |
| [`scripts/run_planner_only.sh`](scripts/run_planner_only.sh) | 런치 → 비교 → 종료를 한 번에 실행. DDS 탐색 범위 기본값은 `LOCALHOST` |
| [`docker/Dockerfile`](docker/Dockerfile) | ROS 2 Jazzy + Nav2 planner-only 실행 환경 |
| `tests/` | MOCK 테스트 |
| `results/` | 측정 결과 (실험마다 새 폴더) |

## 비교 조건

| 조건 | 적용 |
| --- | --- |
| 같은 지도·Costmap | 하나의 planner_server와 하나의 global costmap(static + inflation)을 두 플러그인이 공유한다. 측정 전 map_server가 올린 지도의 크기·해상도·원점·frame을 시나리오 지도와 대조한다. 격자 인덱스를 좌표축에 맞춰 계산하므로 지도 원점의 yaw는 0 rad만 지원한다. 지점과 차단 상자의 방향은 도 단위를 그대로 쓴다 |
| 같은 Footprint | `robot_radius` 0.22 m, inflation 0.55 m / 3.0 (Nav2 기본값) |
| 같은 출발·목표 | 시나리오 파일의 고정 Pose. 모든 요청이 `use_start: true`이므로 로봇 현재 위치를 쓰지 않는다 |
| 설정 차이 | `use_astar` 하나만 다르다. 파일에서 검사하고(`check_comparison_pair`), 측정 전 planner_server의 실제 파라미터도 대조한다. 다르면 측정을 거부한다 |
| 방향 | `A → B`와 `B → A`를 별도 실행으로 둔다 (INTERFACES §8.4) |
| 순서 영향 | 반복마다 두 플래너의 실행 순서를 바꾼다 |
| 반복 | 예열 1회(요약에서 제외, `warmup=True`로 기록) + 측정 N회 |
| 기록 | 성공과 실패를 모두 기록한다. 실패는 Nav2 오류 이름(`NO_VALID_PATH` 등)으로 남기고 임의 거리로 대체하지 않는다 |
| 측정 시작 조건 | Action 서버가 검색된 뒤에도 `map_server`·`planner_server`의 lifecycle 상태가 `active`가 될 때까지 기다린다. 서버는 활성화 전에도 검색되고 그동안 요청을 거절하기 때문이다. 제한 시간(`--server-timeout`) 안에 `active`가 아니면 예열도 측정도 하지 않고 끝낸다(결과 폴더를 만들지 않음). 확인한 상태는 `meta.json`의 `lifecycle_before_measuring`에 남는다 |
| 경로 차단 (R1-D) | 시나리오 쌍의 `obstacles` 상자를 점유 칸으로 그린 지도 사본을 `map_server/load_map`으로 넣는다. global costmap에 상자 칸이 모두 lethal로 나타난 것을 확인한 뒤에만 잰다(확인하지 못하면 측정을 거부한다). 같은 쌍을 차단 전 지도와 차단 지도에서 모두 재고, 차단 지도는 `map_version`이 따로 붙는다(`<지도>+<쌍 ID>@<해시>`). 플래너 설정 파일은 바꾸지 않는다 |

## 실행 방법

### Docker (검증한 방법: Windows 11 + WSL2 Ubuntu 24.04 + Docker Engine)

저장소 루트에서 실행한다.

```bash
docker build -t amr-path-planner-bench:jazzy experiments/path_planner/docker
docker run --rm --network none -v "$PWD":/repo amr-path-planner-bench:jazzy bash -c '
  source /opt/ros/jazzy/setup.bash &&
  bash experiments/path_planner/scripts/run_planner_only.sh experiments/path_planner/scenarios/lecture_hall_v1.yaml \
    --run-mode SIM --repeat 30 --warmup 1 --git-commit <측정한 코드 커밋> --note "planner-only"'
```

`--network none`을 쓰면 다른 PC나 로봇의 ROS 노드와 DDS가 섞이지 않는다.

### Ubuntu 24.04 + ROS 2 Jazzy (직접 설치) — [미확인: Docker에서만 실행함]

```bash
sudo apt install ros-jazzy-nav2-planner ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager
source /opt/ros/jazzy/setup.bash
bash experiments/path_planner/scripts/run_planner_only.sh experiments/path_planner/scenarios/lecture_hall_v1.yaml \
  --run-mode SIM --repeat 30 --warmup 1
```

런치와 비교를 따로 띄우려면 `ros2 launch experiments/path_planner/launch/planner_bench.launch.py map:=<map.yaml>`을 실행한 뒤,
다른 터미널에서 `python3 experiments/path_planner/scripts/run_compare.py --scenarios <yaml> --run-mode SIM`을 실행한다.

### 최소 여유와 마지막 접근 방향 표

`--params`로 다른 설정 파일을 주면 런치도 그 파일로 뜬다. 측정이 끝난 결과 폴더에 `approach_report.py`를 실행한다(ROS 불필요).

```bash
bash experiments/path_planner/scripts/run_planner_only.sh experiments/path_planner/scenarios/classroom_sim_board_detour.yaml \
  --params experiments/path_planner/config/navfn_compare_real_draft.yaml --run-mode SIM --repeat 30 --warmup 1
python3 experiments/path_planner/scripts/approach_report.py experiments/path_planner/results/<experiment_id> --svg
```

실측 지도는 `reverify.sh`로 저장소 밖에서 잰다(측정과 표 생성을 한 번에): [`DEMO_ROUTE_PREP.md`](DEMO_ROUTE_PREP.md#실측본-재검증).

```bash
bash experiments/path_planner/scripts/reverify.sh <scenario.yaml> <저장소 밖 결과 폴더>
python3 experiments/path_planner/scripts/yaw_proposal.py experiments/path_planner/results/<experiment_id>   # 이미 있는 결과에서 정차 방향 제안만
```

### MOCK 테스트

```bash
python3 -m pytest experiments/path_planner/tests -q      # PyYAML, pytest 필요. ROS 불필요
```

## 실행 환경 차이 — 다른 PC 결과와 비교할 때

팀 기준은 Ubuntu 24.04 + ROS 2 Jazzy + Python 3.12다. Docker 이미지도 같은 기준(`ros:jazzy-ros-base`, Ubuntu 24.04)이라 코드와 설정은 그대로 쓸 수 있다.
다만 환경에 따라 비교할 수 있는 값이 다르다.

| 값 | 환경 영향 | 다룰 방법 |
| --- | --- | --- |
| 경로 길이·성공 여부·오류 코드 | Nav2 버전·설정·지도가 같으면 플랫폼과 무관해야 한다. **교차 확인 (A, PR #5 리뷰):** Ubuntu 24.04 ARM64(UTM) + Nav2 1.3.14에서 기본 비교 480/480, R1-D 480/480이 재현됐다. 성공·실패 건수와 실패 사유가 같았고 평균 계획 경로 길이는 0.0001 m까지 같았다. 시작 조건을 고친 뒤의 R1-D도 480/480, `GOAL_REJECTED` 0건으로 재현됐다. 같은 PC에서도 Nav2를 새로 띄운 실행끼리 R1-C가 최대 0.0026 m 달랐던 적이 있다 ([실험 기록](EXPERIMENT_LOG.md)) | 다른 환경에서 같은 명령을 실행하고 `summary.csv`의 `planned_distance`를 비교한다. 수 mm는 허용 오차로 본다 |
| `planning_time`, `roundtrip_time` | CPU와 가상화 방식(WSL2·Docker, UTM VM, 로봇 PC)에 따라 달라진다 | 같은 실험(같은 세션) 안에서 A*와 Dijkstra만 비교한다. 다른 PC 결과와 절대값을 비교하지 않는다 |
| Nav2 버전 | Docker 이미지는 빌드 시점의 최신 apt 패키지를 받는다 (현재 1.3.14) | `meta.json`의 `env.nav2_planner`를 확인한다. 버전이 다르면 결과를 따로 본다 |
| Mac (ARM64) | macOS에서는 Jazzy를 직접 실행하지 않고 Ubuntu VM이나 Docker를 쓴다. `ros:jazzy-ros-base`에는 arm64 이미지가 있다. **[미확인]** 이 Dockerfile로 arm64 빌드는 해 보지 않았다 | VM 결과는 VM 환경 결과로 표시한다 (AGENTS.md §7) |
| 실차(REAL) | WSL2 기본 네트워크(NAT)의 Docker에서는 로봇과 DDS 탐색이 되지 않는다 | REAL 실험은 로봇과 같은 네트워크의 Ubuntu PC에서 C·D와 조율해 진행한다 **[초안-팀합의필요]** |
| Gazebo Harmonic 주행 | Docker에서 GUI·GPU 렌더링(LiDAR 센서)은 추가 설정이 필요하다. legacy 월드는 Gazebo Classic 형식이다 | 주행 비교는 D의 Nav2 실행 환경에서 함께 진행한다 **[초안-팀합의필요]** |

결과의 실행 환경은 `meta.json`의 `env`(ROS·Nav2 버전, `bench_env`, 플랫폼, CPU 수)에 남는다.

## 결과 형식

`results/<UTC 시각>_<run_mode>_<scenario_set>/` 폴더에 다음 파일을 쓴다. 기존 폴더는 덮어쓰지 않는다.

| 파일 | 내용 |
| --- | --- |
| `trials.csv` | 시행 1건당 1행. 앞쪽 열은 `docs/INTERFACES.md` §4.7 ExperimentResult 순서다. 주행 항목(`actual_distance`, `execution_time`, `goal_success`, `mission_success`, `controller_id`)은 이 실험에서 측정하지 않으므로 비워 둔다 |
| `summary.csv`, `summary.md` | 실행·플래너별 성공률, 경로 길이 평균·표준편차·범위, 계획 시간 중앙값·최대, 실패 사유. 예열은 제외 |
| `meta.json` | 버전, 측정 코드 커밋, 실행 환경(ROS·Nav2 버전, Docker 이미지), 실제 로드된 지도, planner_server 실제 파라미터 |
| `paths.json` | 요청(지도 변형·플래너·출발·목표)마다 반환된 서로 다른 경로의 점과 횟수. 2026-12-28 측정부터 쓴다. 횟수에는 예열이 포함된다 |
| `approach.md`, `approach.csv`, `goal_sides.csv`, `paths_<구간>.svg` | `approach_report.py`가 만든다. 최소 여유·마지막 접근 방향 표, 지점 주변 여유, 경로 그림. 지표 정의는 [`CLASSROOM_APPROACH.md`](CLASSROOM_APPROACH.md#지표) |
| `yaw_proposal.md`, `yaw_proposal.csv`, `yaw_routes.csv`, `yaw_round_trips.csv` | `yaw_proposal.py`가 만든다. 지점별 제안 yaw, 구간별 출발·도착 방향, HOME 왕복에서 도는 각도 |

| 열 | 단위·의미 |
| --- | --- |
| `planned_distance` | m, 계획 경로 Pose 사이 거리 합. **실제 주행 거리가 아니다** |
| `planning_time` | ms, planner_server가 결과에 보고한 계산 시간. 보고하지 않으면 빈 값 |
| `roundtrip_time` | ms, 요청 전송부터 결과 수신까지 (DDS·액션 왕복 포함) |
| `path_end_error` | m, 경로 마지막 Pose와 요청 목표 사이 거리 (NavFn `tolerance`로 목표 근처에서 끝난 경우 확인용) |
| `plan_success` / `expectation_met` | 경로 생성 여부 / 시나리오 `expect`와 일치 여부 |
| `config_version`, `map_version`, `scenario_version` | `<파일 이름>@<내용 SHA-256 앞 12자리>`. 텍스트 파일은 줄바꿈(CRLF/LF)을 정규화해서 해시한다. 설정·지도·시나리오가 바뀌면 값이 달라지므로 결과를 버전별로 나눌 수 있다 |
| `map_variant` | 차단 지도에서 잰 행이면 쌍 ID(예: `R1-D1`), 시나리오 지도 그대로면 빈 값 |
| `obstacle_hits` | 경로 Pose 중 그 쌍의 상자 안에 든 개수. 상자가 있는 쌍의 성공 경로에만 쓴다. 차단 전 경로가 0보다 크면 원래 경로가 상자 자리를 지났다는 뜻이다 |

`map_variant`·`obstacle_hits`(`trials.csv`)와 `map_variant`·`obstacle_crossings`(`summary.csv`)는 R1-D와 함께 **맨 뒤에 추가한 열**이다. 앞쪽 열의 순서와 의미는 첫 측정 결과와 같다.

## 측정 결과 — SIM (planner-only)

실험 [`20261118T061956Z_SIM_lecture_hall_v1`](results/20261118T061956Z_SIM_lecture_hall_v1/summary.md).
측정 코드 `6084b6e`, `navfn_compare@b6b5e3a1039a`, `lecture_hall_real@4995e81c1fb1`, `lecture_hall_v1@81133c5442f3`.
환경: Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14, Python 3.12.3), WSL2, 8 스레드 CPU.
Gazebo·AMCL·LiDAR는 쓰지 않았다. 예열 1회와 측정 30회.

| 실행 | 기대 | 성공 A* / Dijkstra | 경로 길이 A* / Dijkstra (m) | 계획 시간 중앙값 A* / Dijkstra (ms) |
| --- | --- | --- | --- | --- |
| R1-A:fwd 개방 | success | 30/30 / 30/30 | 6.6 / 6.6 | 0.3435 / 0.5305 |
| R1-A:rev | success | 30/30 / 30/30 | 6.6 / 6.6 | 0.3345 / 0.543 |
| R1-B:fwd 장애물 우회 | success | 30/30 / 30/30 | 8.7573 / 8.6559 | 0.496 / 0.614 |
| R1-B:rev | success | 30/30 / 30/30 | 8.5323 / 8.5294 | 0.8665 / 0.767 |
| R1-C:fwd 좁은 통로 | success | 30/30 / 30/30 | **17.5687** / 9.239 | 1.0385 / 0.8485 |
| R1-C:rev | success | 30/30 / 30/30 | 8.9546 / 9.1211 | 0.9135 / 0.8245 |
| FAIL-WALLED 벽으로 막힘 | failure | 0/30 / 0/30 (`NO_VALID_PATH`) | - | 보고 안 됨 |
| FAIL-OFFMAP 지도 밖 | failure | 0/30 / 0/30 (`GOAL_OUTSIDE_MAP`) | - | 보고 안 됨 |

관찰한 사실 (이 지도·이 설정에 한함):

- 도달 가능한 6개 실행에서 두 설정 모두 30/30 성공했고, 경로 끝이 목표와 일치했다(`path_end_error` 0.0 m).
  도달 불가 2건은 두 설정 모두 실패로 남았다. 480개 측정 시행 모두 기대 결과와 일치했다.
- 같은 조건 30회의 경로 길이 표준편차는 모든 실행에서 0.0이었다. 정적 지도에서는 계획 결과가 반복마다 같았다.
- R1-C 정방향에서 NavFn A* 경로가 Dijkstra보다 8.33 m(약 1.9배) 길었고, 역방향에서는 A*가 0.17 m 짧았다.
  같은 쌍도 방향에 따라 결과가 달라지므로 방향별 계산(INTERFACES §8.4)이 필요하다.
- 계획 시간은 모든 실행에서 중앙값 1.04 ms 이하였다. A*는 R1-A 양방향과 R1-B 정방향에서 더 빨랐고, R1-B 역방향과 R1-C 양방향에서는 더 느렸다.
- 실패 응답에서는 planner_server가 `planning_time`을 0으로 보내 빈 값으로 기록했다. `error_msg`는 비어 있었다(Nav2 1.3.14).
- `roundtrip_time`(약 6~20 ms)은 통신 왕복이 대부분이라 알고리즘 비교에는 `planning_time`을 쓴다.

이 결과는 임시 지도 한 곳에서 계획만 비교한 것이다. 최종 플래너 선정(P-009)에는 공식 지도, Gazebo 주행 비교, 실차 검증(D 협업)이 더 필요하다.

## 측정 결과 — R1-D 경로 차단, SIM (planner-only)

실험 [`20261119T012513Z_SIM_lecture_hall_v1_r1d`](results/20261119T012513Z_SIM_lecture_hall_v1_r1d/summary.md).
측정 코드 `a3c9822`, 설정 `navfn_compare@b6b5e3a1039a`(첫 측정과 같음), 시나리오 `lecture_hall_v1_r1d@a663bec775cf`.
지도: 차단 전 `lecture_hall_real@4995e81c1fb1`, 차단 후 `lecture_hall_real+R1-D1@c254d94b7898`(복도 2 막음), `lecture_hall_real+R1-D2@07dc060afa8c`(복도 2·3·4 막음).
환경은 첫 측정과 같다. 예열 1회 + 30회.

| 실행 | 지도 | 기대 | 성공 A* / Dijkstra | 상자 자리 통과 A* / Dijkstra | 경로 길이 A* / Dijkstra (m) | 계획 시간 중앙값 A* / Dijkstra (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| R1-D1:fwd 홈 → 복도 2 앞 | 차단 전 | success | 30/30 / 30/30 | 30/30 / 30/30 | 6.6997 / 6.6895 | 0.4375 / 0.481 |
| R1-D1:fwd | 차단 후 | success | 30/30 / 30/30 | 0/30 / 0/30 | **12.0787** / 10.935 | 0.6395 / 0.832 |
| R1-D1:rev | 차단 전 | success | 30/30 / 30/30 | 30/30 / 30/30 | 6.5818 / 6.5734 | 0.6455 / 0.87 |
| R1-D1:rev | 차단 후 | success | 30/30 / 30/30 | 0/30 / 0/30 | 10.8343 / 10.8513 | 1.1405 / 0.861 |
| R1-D2:fwd 홈 → 강단 오른쪽 | 차단 전 | success | 30/30 / 30/30 | 30/30 / 30/30 | 12.4477 / 12.4395 | 0.6875 / 1.263 |
| R1-D2:fwd | 차단 후 | failure | 0/30 / 0/30 (`NO_VALID_PATH`) | - | - | 보고 안 됨 |
| R1-D2:rev | 차단 전 | success | 30/30 / 30/30 | 30/30 / 30/30 | 12.2798 / 12.2415 | 1.2625 / 0.9985 |
| R1-D2:rev | 차단 후 | failure | 0/30 / 0/30 (`NO_VALID_PATH`) | - | - | 보고 안 됨 |

관찰한 사실 (이 지도·이 상자 배치에 한함):

- 측정 480회가 모두 기대와 일치했다. 차단 전 경로는 모든 실행에서 상자 자리를 지났다(경로 Pose 12개가 상자 안). 상자가 원래 경로를 막는 위치였다는 뜻이다.
- **경로 재생성 (R1-D1):** 차단 후 두 설정 모두 30/30 다른 세로 복도로 도는 경로를 만들었고, 상자 자리를 지나지 않았다.
  - 정방향에서는 A* 경로가 Dijkstra보다 1.14 m(10.5%) 길었다. 차단 전보다 A*는 5.38 m, Dijkstra는 4.25 m 늘었다.
  - 역방향에서는 A*가 0.017 m 짧았다. R1-C처럼 한 방향에서만 A*가 먼 길을 골랐다.
- **실패 처리 (R1-D2):** 차단 후 두 설정 모두 0/30이었다. 오류는 `NO_VALID_PATH`(코드 208)였고 경로를 내지 않았다. 실패 응답에는 `planning_time`이 보고되지 않았다(첫 측정과 같음).
- 30회 반복의 경로 길이 표준편차는 모두 0.0이었다. 세 번의 별도 실행(시험 실행, 이전 코드 측정, 이 측정)에서 경로 길이가 소수 넷째 자리까지 같았다.
- 이전 Humble 연구의 R1-D1(정방향만, [`legacy_r1` §7.1](legacy_r1/experiments/r1/README.md))과 경향이 같다. Humble 값은 A* 12.565 ± 0.265 m, Dijkstra 10.942 m였다. Jazzy에서는 A* 길이도 반복마다 같았다.
- 지도를 바꾼 뒤 costmap 반영을 확인하기까지 0.4~1.0 s 걸렸다.
- `roundtrip_time`은 같은 실행 안에서 요청이 쌓일수록 커졌다(차단 전 묶음 반복 0 → 30: 14.3 → 23.5 ms). 첫 측정도 마찬가지였다(7.2 → 18.1 ms).
  왕복 시간은 실행 순서의 영향을 받으므로 알고리즘 비교에는 쓰지 않고 `planning_time`만 쓴다. 실패 응답의 왕복 시간(약 15 ms)도 실패 판정 속도로 읽지 않는다.

이 실험은 **정적 지도에 상자를 그려 넣고 계획만 비교**한 것이다.
NavFn은 요청마다 costmap 전체에서 새로 계산하므로 차단 후 계획이 곧 경로 재생성이다.
주행 중에 상자를 언제 감지하고 BT가 언제 재계획하거나 포기하는지는 측정하지 않았다(Gazebo 주행 비교에서 D와 함께 본다).

## 다른 담당과 연동할 때

- **D (Nav2):** `config/navfn_compare.yaml`의 NavFn 블록과 위 재현 명령을 공유한다. `amr_navigation` 배포 설정은 바꾸지 않았다.
  선정 후 배포 설정에 반영할 때는 D와 협의한다. 공식 지도·frame·footprint가 정해지면 같은 값으로 시나리오를 추가한다.
- **C (비용표):** 비용표를 만들 때는 `planner_id`와 `config_version`을 함께 기록하고, `start` + `use_start: true`로 방향별로 계산한다.
  `NO_VALID_PATH`·`GOAL_OUTSIDE_MAP`은 실패로 유지한다. 플래너가 확정되기 전까지 비용표의 플래너 기준은 임시다.
- **E (기록·시각화):** `trials.csv`는 ExperimentResult 열을 앞에 두고 단위는 m·ms다. 예열 행은 `warmup=True`로 표시된다.
  R1-D부터 맨 뒤에 `map_variant`·`obstacle_hits` 열이 붙는다. 열 위치가 아니라 열 이름으로 읽으면 이전 결과와 함께 쓸 수 있다.
- **C (비용표):** 경로가 막힌 구간은 `NO_VALID_PATH` 실패로 온다(R1-D2). 비용표에서도 실패로 두고, 지도·장애물 조건이 바뀌면
  `map_version`이 달라지므로 비용표를 다시 검증한다(INTERFACES §8.4).
- **A·D (실패 처리):** planner-only에서는 막힌 경로가 계획 단계에서 바로 실패로 돌아온다. 주행 중 막힌 경우
  BT의 재계획·복구가 언제 포기하는지는 이 실험 범위가 아니다(이전 Humble 주행에서는 경로가 없을 때 180 s 안에 실패를 알리지 않았다:
  [`legacy_r1` §7.2](legacy_r1/experiments/r1/README.md)). Mission Manager의 시간 상한·진행 감시 정책을 정할 때 참고 자료로 공유한다.

## 후속 PR로 나눈 작업

이 폴더의 다음 작업은 이미 측정까지 했지만, 검토를 나누기 위해 이 PR에서 빼고 후속 PR로 올린다(브랜치 `feat/b-path-planner-followup`에 보존).

1. 경로 품질 지표(장애물까지 거리, 꺾인 각도 합, 0.10 m 간격 길이)와 경로 그림·비교 그래프
2. Gazebo Harmonic 주행 비교 — B의 임시 환경 **[초안-팀합의필요]**
3. Smac Planner 2D를 세 번째 후보로 넣은 비교 **[초안-팀합의필요]**

## 다음 작업 후보

1. A가 대조한 실측 강의실 지도·지점을 받으면 [`reverify.sh`](DEMO_ROUTE_PREP.md#실측본-재검증)로 HOME ↔ S1부터 방향별 구간을 저장소 밖에서 측정하고 표를 A·C·D에게 전달한다.
2. 경로 품질 지표(장애물까지 최소 거리, 매끄러움)와 경로 그림을 추가한다(후속 PR).
3. D와 Gazebo Harmonic에서 주행 비교를 하고(차단 상자를 주행 중에 만나는 R1-D 포함), 이어서 실차 검증(REAL)을 한다.
4. 팀원 환경(네이티브 Ubuntu 또는 Mac VM)에서 같은 명령을 실행해 경로 길이가 일치하는지 교차 확인한다.
5. 결과를 모아 [`REPORT.md`](REPORT.md)를 채우고, P-009 선정 근거를 A에게 제출한다.
