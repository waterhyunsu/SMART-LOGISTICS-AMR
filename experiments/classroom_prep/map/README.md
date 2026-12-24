# 강의실 지도 파일 점검과 HOME ↔ S1 계획 양식

D는 지도와 지점 파일을 점검하고 B는 같은 파일로 양방향 계획 입력을 준비한다. 두 도구는 ROS 노드, 네트워크, 경로 계산기와 로봇을 사용하지 않는다. **파일 검사를 통과해도 주행 승인은 없다.**

저장소 루트에서 Python 3.12, PyYAML, Pillow를 사용한다. 테스트에는 pytest가 필요하다.

## A · 지도에서 정차 위치와 방향 고르기

[목적지 초안 도구](draft_points.py)는 브라우저에서 바로 열 수 있는 HTML 한 개를 만든다. ROS와 서버가 필요 없다. 먼저 공개 SIM 지도로 연습할 수 있다.

```bash
dir=$(mktemp -d)
python3 -m experiments.classroom_prep.map.draft_points --sim-example "$dir/example.html"
echo "$dir/example.html"
```

1. 출력 경로의 HTML을 브라우저로 연다. 지점 목록에서 HOME을 선택한 뒤 로봇이 **멈출 중심**을 누른 채 **바라볼 방향**으로 끌어 놓는다. 화살표는 전면 방향을 나타낸다.
2. S1부터 나머지 지점도 지정한다. 목록에서 지점을 다시 고르면 수정할 수 있다. 미확인·점유·중복 셀은 선택할 수 없다. 지도 좌표는 셀 중심으로 맞추므로 같은 셀 안의 기존 SIM 좌표와 작은 차이가 날 수 있다.
3. **초안 JSON 저장**으로 `moveit-draft.json`을 내려받는다. 일부만 표시해도 저장할 수 있다. 새로고침하면 저장하지 않은 변경은 사라진다.
4. **불러오기**에서 같은 지도에 저장한 JSON을 선택한다. 원본 두 파일의 해시, 빈 셀, 중복과 방향을 다시 확인한다. 다른 지도 또는 잘못된 초안이면 현재 선택을 유지한다.

HOME–S1 직선거리가 [단일 구간 시험 범위](../real_field/README.md#목표-전달-모드)를 벗어나면 별도 안내가 뜬다. 일반 지점의 초안 저장에는 제한을 두지 않는다. 실제 통행 여유와 경로 길이는 따로 확인한다.

강의실에서는 원본 `map.yaml`과 같은 폴더의 PGM을 사용한다. 아래 예시에서 `map_yaml`과 `draft`는 각각 원본 지도와 브라우저에서 저장한 초안 파일의 경로다. 지도·생성한 HTML·다운로드한 JSON은 모두 비공개로 보관한다. HTML 생성기는 다른 Git 작업 폴더를 포함해 저장소 안으로의 출력을 거절한다. 브라우저에서 내려받는 JSON의 저장 경로와 권한은 도구가 제어할 수 없다. 다운로드 전에 저장소 밖의 본인 전용 폴더를 선택하고 공용 다운로드 폴더에 사본을 남기지 않는다.

```bash
python3 -m experiments.classroom_prep.map.draft_points --map "$map_yaml" "$dir/preview.html"
# 이어서 검토할 때만 실행한다. 지도 두 파일의 SHA-256과 후보 셀을 다시 검사한다.
python3 -m experiments.classroom_prep.map.draft_points --map "$map_yaml" --draft "$draft" "$dir/review.html"
```

**이 파일은 실측 지점으로 사용할 수 없다.** 초안은 `motion_authorized=false`와 `candidates`에 후보 중심(m)과 방향(rad)을 담는다. D가 AMCL과 현장 차체 여유를 확인하고 별도로 작성한 `waypoints.yaml`과 검사 결과 `d.json`이 있어야 아래 인수 절차를 진행한다.

지도·플래너 회귀 검사는 `python3 -m pytest -q experiments/classroom_prep/map experiments/path_planner/tests`로 실행한다. Playwright와 Chromium을 갖춘 환경에서는 가로 화면(780×360)에서 다섯 지점 선택, 저장, 재검증도 검사한다.

## A · 시연 후보의 방향별 경로와 관제 표시

`python3 -m experiments.classroom_prep.map.draft_routes "$map_yaml" "$draft" "$dir/routes"`로 저장소 밖의 새 폴더를 만든다. 두 원본의 해시와 다섯 지점을 확인한 뒤 지도 사본과 다음 두 파일을 개인 권한으로 저장한다.

- `scenario.yaml`은 B의 [계획 전용 검사](../../path_planner/README.md)에 넣을 10쌍이다. 양방향 20구간을 각각 계획한다. 시작 방향과 도착 방향은 도 단위로 변환한다. `expect: success`는 검사할 가설이다. 결과는 반드시 저장소 밖의 전용 폴더에 기록한다. 공개 기본 설정은 미확인 셀을 허용하므로 통행 가능 여부는 별도 대조한다.
- `stops.json`은 E의 `NAV_STOPS_FILE` 표시 형식이다. `revision`은 초안 전용으로 `draft-`로 시작한다. 실측 버전으로 표시하거나 실차 서버에 등록하지 않는다. 원본이나 지점을 수정하면 새 폴더에서 다시 내보낸다.

실측 인수용 `d.json`, `waypoints.yaml`은 생성하지 않는다. 넓은 시연 배치는 계획 전용 검사에서 평가하고, 짧은 왕복만 [격리 BENCH](../real_field/README.md)로 확인한다.

## D · SIM 지도 파일 확인

[② 고정 보드 우회 지도](../../classroom_sim/2026-12-14/planning/maps/board_detour.yaml)와 [모의 지점](../../classroom_sim/2026-12-14/planning/waypoints.yaml)을 사용한다. 아래 좌표는 SIM 전용이다.

```bash
p=experiments/classroom_sim/2026-12-14/planning
python3 experiments/classroom_prep/map/check_map.py "$p/maps/board_detour.yaml" "$p/waypoints.yaml"
```

| 모의 지점 | x, y (m) | yaw (rad) | PGM 좌상단 기준 열, 행 |
|---|---|---|---|
| HOME | 2.20, 2.35 | 0 | 46, 36 |
| S1 | 3.45, 2.35 | 0 | 71, 36 |

`file_check`가 `OK`이면 B와 지도 YAML, PGM, 지점 YAML의 SHA-256 세 개를 대조한다. `motion_authorized`는 항상 `false`다. 지점별로 중심이 놓이는 셀만 검사한다. 차체 여유, 지점 사이의 연결, 위치 추정과 현장 정지 수단은 미확인이다.

Windows에서 YAML 두 개만 해시가 다르면 먼저 줄바꿈을 확인한다. 이 저장소의 SIM 입력은 YAML을 LF로 고정하고 PGM은 변환하지 않는다. 기존 체크아웃에 CRLF가 남으면 작업 파일을 보존하고 새 체크아웃에서 세 파일을 다시 검사한다. 현장 원본은 임의 변환하지 않는다.

## B · 양방향 입력과 빈 결과표 생성

```bash
out="$(mktemp -d)/pair"
python3 -m experiments.classroom_prep.map.prepare_pair --sim-example "$out"
cat "$out/scenario.yaml" "$out/results.template.csv"
```

[플래너 비교 설정](../../path_planner/config/navfn_compare.yaml)에서 `NavFnDijkstra`의 `use_astar`가 `false`인지 확인한다. 생성한 시나리오를 [B의 오프라인 모듈](../../path_planner/scripts/bench_core.py)로 다시 열어 방향과 버전을 읽는다. 출력은 새 폴더에만 저장한다.

| 파일 | 확인할 내용 |
|---|---|
| `check.json` | D와 같은 세 해시, 지도·설정·시나리오 버전, `planning_performed=false` |
| `map.yaml`, PGM | 원본 바이트를 보존한 지도 사본 |
| `scenario.yaml` | HOME → S1과 역방향. 지점의 yaw를 rad에서 B의 입력 단위인 도로 변환 |
| `results.template.csv` | B의 `TRIAL_FIELDS` 열 순서로 정방향 `fwd`, 역방향 `rev` 한 행씩. 측정 칸은 비어 있음 |

`expected=success`는 시험 가설이다. 실제 계획 성공 여부는 `plan_success`에 기록한다. 후속 승인된 계획 시험에서만 방향별 계획 거리(m), 계산 시간(ms), 실패 사유를 채운다. 실패 시 거리를 비워 둔다. 주행 거리와 도착 여부도 주행을 측정하기 전까지 비워 둔다.

[기존 ② SIM 기록](../../classroom_sim/2026-12-14/planning/results/navfn_paths.csv)에서 `board_detour`와 `NavFnDijkstra`를 고르면 HOME → S1은 2.9577 m, S1 → HOME은 2.9073 m다. 이전 계획값이므로 새 결과표에 옮기지 않는다.

기존 `run_compare.py`는 A*와 Dijkstra 두 설정을 함께 실행한다. 이번 파일 점검에서는 호출하지 않는다. B의 비교용 플래너 ID `NavFnDijkstra`와 [통합 설정 예시](../../classroom_sim/2026-12-14/detour/t08_profile/common_nav2.yaml)의 `GridBased`는 이름이 다르다. 실제 사용할 ID와 설정은 D와 대조한다.

## 현장 파일을 받은 뒤

D는 [빈 지점 양식](waypoints.template.txt)을 별도의 `waypoints.yaml`로 복사한 뒤 확인한 좌표를 기입한다. `null`이 남아 있으면 검사를 보류한다. 저장소 루트에서 실행한다. 아래 경로는 세 파일을 모아 둔 별도 폴더로 바꾼다.

```bash
dir="$HOME/maps/classroom_YYYYMMDD_r01"
python3 experiments/classroom_prep/map/check_map.py "$dir/map.yaml" "$dir/waypoints.yaml"
python3 -m experiments.classroom_prep.map.prepare_pair --files "$dir/map.yaml" "$dir/waypoints.yaml" "$(mktemp -d)/pair"
```

- 지도 YAML의 `image`에는 같은 폴더의 일반 PGM 파일명만 쓴다. 8비트 회색조, trinary, 양의 해상도, 회전 없는 원점만 지원한다.
- 지점은 `frame_id: map` 기준이다. 중복 키, 같은 셀, 지도 밖, 미확인·점유 셀은 보류한다. 표의 셀 번호는 십진값 기준이며 위·오른쪽 외곽선은 지도 밖으로 본다.
- ROS 지도 메시지의 해상도는 float32여서 셀 경계에서는 다른 칸을 가리킬 수 있다. 두 계산 중 하나라도 점유·미확인·범위 이탈·지점 중복이면 보류한다. ② SIM의 0.05 m를 float32로 변환해 계산하면 HOME은 (45, 37), S1은 (70, 37)이다. 두 기준 모두 빈 셀이다. 실측 지점은 D가 실제 비용지도에서도 다시 확인한다.
- B의 지도 버전과 세 파일 해시는 사본 대조용이다. 현장 지도 버전과 C의 비용표 버전을 별도로 기록한다. 현장 파일과 사본이 든 출력 폴더는 공개 저장소에 올리지 않는다.
- 회귀 검사는 저장소 루트에서 `python3 -m pytest -q experiments/classroom_prep/map experiments/path_planner/tests`로 실행한다.

## A · B 입력 폴더와 D 검사 결과 대조

B의 `prepare_pair` 출력 디렉터리와 D의 `check_map.py` 표준 출력 JSON이 필요하다. 아래는 저장소 루트에서 ② SIM 예제를 재현하는 방법이다.

```bash
out="$(mktemp -d)"
p=experiments/classroom_sim/2026-12-14/planning
python3 experiments/classroom_prep/map/check_map.py "$p/maps/board_detour.yaml" "$p/waypoints.yaml" > "$out/d.json"
python3 -m experiments.classroom_prep.map.prepare_pair --sim-example "$out/pair"
python3 -m experiments.classroom_prep.map.reconcile --sim-example "$out/pair" "$out/d.json"
```

팀에서 전달받은 파일은 다음 형식으로 대조한다. B도 같은 원본으로 `--files`를 사용해 만든 폴더를 제공해야 한다.

```bash
python3 -m experiments.classroom_prep.map.reconcile --files "$map_yaml" "$waypoints_yaml" "$pair_dir" "$d_json"
```

- [reconcile.py](reconcile.py)는 D의 판정과 원본, B의 해시, 지도 사본, 시나리오와 **측정 전** CSV를 대조한다. 비교 대상의 원본과 양식을 덮어쓰지 않는다. 측정 결과는 별도 파일에 기록한다.
- `map_revision`은 지도 YAML, PGM, 지점 YAML 순서로 세 파일의 SHA-256 원시 바이트를 이어 다시 SHA-256으로 계산한다. 개행 차이도 버전 차이다. 불일치 시 각자 받은 원본 파일과 체크아웃 방식을 먼저 확인한다.
- `NavFnDijkstra`는 B의 비교용 ID이고 `GridBased`는 통합 설정의 ID다. 사용 시 실행 중인 플러그인과 `use_astar=false`를 확인한다. 파일 일치는 경로 생성·위치 추정·주행 승인과 별개다.

## 12월 17일 · 강의실 ② 정적 경로 확인

A가 B의 [계획 전용 실행기](../../path_planner/launch/planner_bench.launch.py)와 D의 [통합 설정](../../classroom_sim/2026-12-14/detour/t08_profile/common_nav2.yaml) 중 전역 플래너와 팽창 레이어를 조합했다. Ubuntu 24.04 ARM64, Jazzy, Nav2 1.3.14에서 `ComputePathToPose`에 출발점을 지정해 각 방향을 1회씩 계산했다. 실행 중 `GridBased`의 NavFn Dijkstra, `use_astar=false`, 로봇 반경 0.22 m, 팽창 반경 0.70 m를 확인했다.

| 방향 | 지도상의 우회 방향 | 계획 거리 | 경로 점 | 경로 끝점과 목표 XY 차이 |
|---|---|---:|---:|---:|
| HOME → S1 | 보드 아래 | 3.3212 m | 131 | 0 m |
| S1 → HOME | 보드 위 | 2.9729 m | 118 | 0 m |

[요청별 결과](2026-12-17/trials.csv) · [실행 설정](2026-12-17/meta.json) · [반환된 XY 좌표](2026-12-17/paths.json)

두 경로 모두 확인해야 한다. 정적 지도와 팽창 레이어, 고정 TF와 `base_footprint`를 썼다. D의 전체 주행 구성에는 `base_link`와 장애물 레이어도 있다. 실제 차체의 통과 여유, 주행 거리, 정차 오차는 미확인이다. 다른 팽창 반경을 적용한 과거 결과와 구분한다.

## D의 AMCL 기록 검토 [초안-팀합의필요]

선택 검사다. D가 정지와 위치 추정 상태를 확인한 뒤 별도 비공개 CSV에서 같은 회차의 5개 서로 다른 메시지를 지점마다 시각 순으로 기록한다. HOME·S1 두 곳 또는 다섯 곳만 넣는다. 빈 기록지에서 측정하지 않은 행은 빼고, stamp_ns에는 원본 헤더 시각을 정수 ns로 넣는다. 스프레드시트에서 긴 정수를 반올림하지 않도록 텍스트로 보존한다.

```text
id,frame_id,stamp_ns,x_m,y_m,yaw_rad,var_x,var_y
```

```bash
python3 -m experiments.classroom_prep.map.survey_review "$map_yaml" "$samples_csv"
```

[D의 설정 초안](../../../ros2_ws/src/amr_navigation/REAL_NAV2.md)에 맞춰 x·y 분산(공분산 0·7번, m²)을 각각 0~0.0025로 확인한다. 표본 쌍 사이의 최대 거리는 2cm, 최대 방향 차이는 0.03rad 이내로 두었다. ±π에서 방향을 원형 평균하고 평균 위치의 중심 셀을 대조한다. 결과에 좌표가 있으므로 비공개로 유지한다. 이 검사는 표본의 실제 출처·정지·회전 여유를 보증하지 않으며 waypoints.yaml과 d.json을 만들지 않는다. 원본 대조와 현장 실측 인수 절차는 그대로 따른다.
