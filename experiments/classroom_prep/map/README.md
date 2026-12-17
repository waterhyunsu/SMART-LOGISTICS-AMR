# 강의실 지도 파일 점검과 HOME ↔ S1 계획 양식

D는 지도와 지점 파일을 점검하고 B는 같은 파일로 양방향 계획 입력을 준비한다. 두 도구는 ROS 노드, 네트워크, 경로 계산기와 로봇을 사용하지 않는다. **파일 검사를 통과해도 주행 승인은 없다.**

저장소 루트에서 Python 3.12, PyYAML, Pillow를 사용한다. 테스트에는 pytest가 필요하다.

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
