# 실험 기록 — 연구 1 전역 경로 탐색 (B · 정지호)

> 날짜순 기록이다. 측정할 때마다 맨 아래에 항목을 추가한다. 이미 쓴 항목은 고치지 않고, 정정할 내용은 새 항목에 적는다.
> 숫자 결과는 `results/<실험 ID>/`의 원자료가 기준이다. 이 기록에는 목적, 바꾼 조건, 관찰, 문제와 원인을 적는다.
> 종합 분석과 선정 근거는 [`REPORT.md`](REPORT.md)에 정리한다. 이전(Humble) 연구의 실험은 [`legacy_r1/experiments/r1/README.md`](legacy_r1/experiments/r1/README.md) §7에 있다.

**항목 양식**

```markdown
## <날짜> — <실험 ID 또는 "시험 실행">
- 목적:
- 실행 모드: MOCK / SIM / REAL (세부)
- 조건: 코드 커밋, config_version, map_version, scenario_version, 환경, 반복
- 이전 실험 대비 바꾼 조건:
- 관찰: (측정한 사실만)
- 문제와 원인: (원인을 확인하지 못했으면 [미분석])
- 다음:
```

---

## 2026-11-18 — 시험 실행 (결과 보관 안 함)

- **목적:** Jazzy 컨테이너에서 런치 → 비교 → 종료 흐름이 동작하는지 확인한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** `navfn_compare@b6b5e3a1039a`, `lecture_hall_real@4995e81c1fb1`, `lecture_hall_v1@81133c5442f3`,
  Docker `amr-path-planner-bench:jazzy` (Nav2 1.3.14). 예열 0회, 반복 1회. 결과는 컨테이너 안 `/tmp`에만 썼다.
  실험 ID `20261118T060817Z_SIM_lecture_hall_v1`.
- **이전 실험 대비 바꾼 조건:** 첫 실행.
- **관찰:**
  - 지도와 플래너 파라미터 대조가 통과했다. 16개 요청이 모두 응답했다.
  - 도달 불가 2건은 `NO_VALID_PATH`, `GOAL_OUTSIDE_MAP`으로 실패했다.
  - Jazzy `planner_server`는 성공 응답에 `planning_time`을 채웠다.
- **문제와 원인:** 비교가 끝난 뒤 `run_planner_only.sh`가 종료 단계에서 멈췄다.
  원인은 비대화형 셸의 백그라운드 작업이 SIGINT를 무시한다는 점이었다. 종료 신호를 SIGTERM으로 바꾸고 시간 제한을 넣어 고쳤다(`6084b6e`에 포함).
- **다음:** 반복 횟수를 늘려 본 측정을 한다.

## 2026-11-18 — `20261118T061956Z_SIM_lecture_hall_v1`

- **목적:** B 가이드 첫 기능의 완료 조건을 확인한다.
  - 같은 쌍을 명시적 시작 Pose로 두 설정에서 다시 실행한다.
  - 도달 불가 구간이 실패로 남는다.
  - 결과를 설정·지도 버전별로 나눌 수 있다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:**
  - 측정 코드 `6084b6e`
  - 버전: `navfn_compare@b6b5e3a1039a`, `lecture_hall_real@4995e81c1fb1`, `lecture_hall_v1@81133c5442f3`
  - 환경: Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14, Python 3.12.3), Windows 11 + WSL2, 8 스레드
  - 반복: 예열 1회 + 30회, 반복마다 플래너 순서 교대
- **이전 실험 대비 바꾼 조건:** 시험 실행보다 반복 횟수를 늘리고 예열 1회를 넣었다. 설정·지도·시나리오는 같다.
- **관찰:**
  - 측정 480회가 모두 기대와 일치했다. 도달 가능 6개 실행은 두 설정 모두 30/30이고, 도달 불가 2개 실행은 두 설정 모두 0/30이다.
  - 성공 경로는 모두 목표에서 끝났다(`path_end_error` 0.0 m).
  - 30회 안에서 경로 길이 표준편차는 모든 실행에서 0.0이었다.
  - R1-C 정방향에서 A*가 17.5687 m, Dijkstra가 9.239 m였다. 역방향은 8.9546 / 9.1211 m였다.
  - 계획 시간 중앙값은 0.33~1.04 ms였다.
  - 실패 응답의 `planning_time`은 0으로 와서 빈 값으로 기록했다. `error_msg`는 비어 있었다.
  - 시험 실행(예열 없음, 1회)과 비교하면 R1-A·R1-B 경로 길이는 같았다. R1-C에서는 최대 0.0026 m 달랐다
    (Dijkstra 정방향: 시험 9.2416 / 본 측정 9.239 m, A* 역방향: 8.9535 / 8.9546 m).
- **문제와 원인:**
  - 실행 중에는 문제가 없었다.
  - 시험 실행과의 R1-C 차이(수 mm)는 원인 **[미분석]**이다. 같은 세션 반복에서는 차이가 없었으므로 Nav2 프로세스를 새로 띄운 것이나 예열 유무와 관련 있을 수 있다. 확인하지는 않았다.
- **다음:**
  - 다른 환경과 경로 길이를 교차 비교할 때는 수 mm 허용 오차를 둔다.
  - 공식 지도가 나오면 새 시나리오로 측정한다.
  - 경로 차단(R1-D) 조건을 추가한다.

## 2026-11-19 — 시험 실행 `20261119T011746Z_SIM_lecture_hall_v1_r1d` (결과 보관 안 함)

- **목적:** R1-D 흐름이 실제 Nav2에서 동작하는지 확인한다. 흐름은 차단 지도 생성 → `map_server/load_map` → costmap 반영 확인 → 측정 → 원래 지도 복귀다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:**
  - 커밋 전 작업 트리의 코드
  - 버전: `navfn_compare@b6b5e3a1039a`, `lecture_hall_real@4995e81c1fb1`, 차단 지도 `+R1-D1@c254d94b7898`·`+R1-D2@07dc060afa8c`, `lecture_hall_v1_r1d@a663bec775cf`
  - 예열 0회, 반복 1회, 결과는 컨테이너 `/tmp`
- **이전 실험 대비 바꾼 조건:** 새 시나리오(R1-D). 플래너 설정은 같다.
- **관찰:**
  - 지도 교체 3번(R1-D1, R1-D2, 원래 지도)이 모두 확인됐다(0.7~1.9 s).
  - 16개 요청이 모두 기대와 일치했다. 차단 전 경로는 모두 상자 자리를 지났다. R1-D1 차단 후에는 두 설정 모두 우회했고, R1-D2 차단 후에는 `NO_VALID_PATH`였다.
- **문제와 원인:** 없음.
- **다음:** 측정 코드를 커밋하고 30회 측정한다.

## 2026-11-19 — `20261119T012011Z_SIM_lecture_hall_v1_r1d` (결과 보관 안 함, 아래 측정으로 대체)

- **목적:** R1-D 본 측정.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** 측정 코드 `b0d963a`, 버전은 시험 실행과 같다. 예열 1회 + 30회.
- **이전 실험 대비 바꾼 조건:** 반복 횟수.
- **관찰:**
  - 측정 480회가 모두 기대와 일치했다. 경로 길이는 시험 실행과 소수 넷째 자리까지 같았다.
  - 실패 응답의 `roundtrip_time` 중앙값이 약 18 ms였다. 시험 실행의 약 1.8 ms보다 10배 컸다.
- **문제와 원인:**
  - 처음에는 측정 코드가 실행 내내 global costmap(약 40 KB, 1 Hz)을 구독하고 모든 메시지를 쌓아 두는 것이 원인이라고 의심했다.
  - 원자료를 보니 `roundtrip_time`이 반복이 진행될수록 커졌다(차단 전 묶음 반복 0 → 30: 9.4 → 16.4 ms).
  - 그런데 구독이 없던 첫 실험(`20261118T061956Z`)에서도 같은 경향이 있었다(7.2 → 18.1 ms). 그래서 구독은 원인이 아니다.
  - R1-D2 차단 실행은 실행 순서상 맨 뒤(약 370번째 요청 이후)에 있어서 값이 컸던 것이다.
  - `roundtrip_time`이 커지는 원인은 **[미분석]**이다.
  - 다만 측정 중에 구독 콜백이 끼어들고 메시지가 계속 쌓이는 것은 고칠 문제라서, 지도를 바꾸는 동안에만 구독하도록 고쳤다(`a3c9822`).
    최종 코드와 결과를 맞추려고 다시 측정했다. 이 실행의 결과 폴더는 저장소에 넣지 않았다.
- **다음:** 고친 코드로 다시 측정한다.

## 2026-11-19 — 시험 실행 `20261119T012322Z_SIM_lecture_hall_v1_r1d` (결과 보관 안 함)

- **목적:** costmap 구독을 지도 교체 중으로만 줄인 코드가 동작하는지 확인한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** 커밋 전 작업 트리(`a3c9822`와 같은 내용). 예열 0회, 반복 1회, 결과는 컨테이너 `/tmp`.
- **이전 실험 대비 바꾼 조건:** 지도 교체 확인 방식.
- **관찰:** 지도 교체 3번이 모두 확인됐다(1.5~2.0 s). 새로 구독하면 다음 costmap 발행(1 Hz)을 기다리므로 이전보다 조금 길다. 기대 결과는 모두 일치했다.
- **문제와 원인:** 없음.
- **다음:** 커밋 후 본 측정.

## 2026-11-19 — `20261119T012513Z_SIM_lecture_hall_v1_r1d`

- **목적:** 기획서 §5.3 R1-D("경로 차단: 경로 재생성·실패 처리")를 같은 조건에서 두 설정으로 비교한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:**
  - 측정 코드 `a3c9822`
  - 버전: `navfn_compare@b6b5e3a1039a`, `lecture_hall_real@4995e81c1fb1`, 차단 지도 `lecture_hall_real+R1-D1@c254d94b7898`·`lecture_hall_real+R1-D2@07dc060afa8c`, `lecture_hall_v1_r1d@a663bec775cf`
  - 환경: Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14), Windows 11 + WSL2
  - 반복: 예열 1회 + 30회, 반복마다 플래너 순서 교대
  - 실행 순서: 차단 전 → R1-D1 차단 → R1-D2 차단 → 원래 지도 복귀
- **이전 실험 대비 바꾼 조건:** 측정 코드가 지도를 바꾸는 동안에만 costmap을 구독한다. 시나리오·설정·지도는 같다.
- **관찰:**
  - 측정 480회가 모두 기대와 일치했다.
  - 차단 전: 4개 실행 모두 두 설정의 경로가 상자 자리를 지났다(경로 Pose 12개).
  - R1-D1 차단 후: 두 설정 모두 60/60 우회했고, 상자 자리를 지나지 않았다.
    - 정방향: A* 12.0787 / Dijkstra 10.935 m. 차단 전 6.6997 / 6.6895 m에서 각각 +5.38 / +4.25 m 늘었다.
    - 역방향: 10.8343 / 10.8513 m.
  - R1-D2 차단 후: 두 설정 모두 0/60, `NO_VALID_PATH`(208)였다. `planning_time`은 보고되지 않았고 `error_msg`는 비어 있었다.
  - 경로 길이 표준편차는 모두 0.0이었다. 앞선 두 실행과 경로 길이가 같았다.
  - 성공 실행의 계획 시간 중앙값은 0.44~1.26 ms였다. R1-D2 역방향 A*에 21.67 ms가 한 번 있었다(중앙값 1.26 ms).
  - 지도 교체 확인에 0.4~1.0 s가 걸렸다.
  - `roundtrip_time`은 이번에도 반복이 진행될수록 커졌다(차단 전 묶음 반복 0 → 30: 14.3 → 23.5 ms).
- **문제와 원인:**
  - R1-D1 정방향에서 A* 경로가 길어진 원인은 **[미분석]**이다(R1-C 정방향과 같은 원인 후보, REPORT §5).
  - `roundtrip_time`이 커지는 원인도 **[미분석]**이다.
- **다음:**
  - 경로 품질 지표와 경로 그림으로 한 방향에서만 A*가 먼 길을 고르는 원인을 확인한다.
  - `roundtrip_time`이 커지는 원인(클라이언트 또는 서버)을 따로 확인한다.
  - 주행 중 차단은 Gazebo 주행 비교에서 D와 함께 본다.

## 2026-11-19 — 교차 검증 (A, Ubuntu 24.04 ARM64 UTM) — PR #5 리뷰로 받은 보고

- **목적:** 다른 환경에서 같은 결과가 나오는지 확인한다. 이 항목은 B가 잰 것이 아니라 A(윤현수)가 PR #5 리뷰에 적은 내용을 옮긴 것이다.
- **실행 모드:** SIM (planner-only)
- **조건:** PR HEAD `fcb7a48`, Ubuntu 24.04 ARM64(UTM), ROS 2 Jazzy, Nav2 1.3.14. 예열 1회 + 30회.
- **이전 실험 대비 바꾼 조건:** 실행 환경(x86_64 WSL2 Docker → ARM64 UTM 가상머신).
- **관찰 (A의 보고):**
  - 단위 테스트 41건 통과.
  - 기본 비교 480/480, R1-D 480/480이 기대와 일치했다. 성공·실패 건수와 실패 사유가 저장소 기록과 같았고, 평균 계획 경로 길이는 0.0001 m까지 같았다.
  - R1-D의 한 실행에서는 측정 80건과 예열 8건이 `GOAL_REJECTED`로 기록됐다. 서버 로그에 `Action server is inactive. Rejecting the goal.`이 있었다. 이 실행은 비교에서 제외했다.
- **문제와 원인:** `ComputePathToPose` 서버는 `planner_server`가 `active`가 되기 전에도 검색된다. 측정 스크립트는 서버 검색만 기다렸기 때문에, 활성화가 늦은 환경에서는 측정이 먼저 시작됐다.
  B의 PC에서는 한 번도 나타나지 않았던 문제다.
- **다음:** 첫 예열 전에 lifecycle `active`를 확인하도록 고친다.

## 2026-11-20 — 시작 경합 재현 시험 (결과 보관 안 함)

- **목적:** 위 문제를 재현하고, 고친 스크립트가 막는지 확인한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** `bc3a0f0`과 같은 내용의 코드, Docker `amr-path-planner-bench:jazzy`. lifecycle manager 없이 `map_server`는 `active`, `planner_server`는 `inactive`(configure만)로 만들었다.
- **이전 실험 대비 바꾼 조건:** 노드 상태를 손으로 만들었다.
- **관찰:**
  - `planner_server`가 `inactive`인 채로 두면 스크립트가 8 s 뒤 "`/planner_server is not active ... (last state: inactive [2])`"로 끝났다. 결과 폴더는 없었고 `planner_server`가 거절한 요청도 0건이었다.
  - 스크립트 시작 5 s 뒤에 `planner_server`를 활성화하면, 스크립트가 기다렸다가 측정했다. 48건이 모두 기대와 일치했고 `GOAL_REJECTED`는 0건이었다. `meta.json`에 확인한 상태가 남았다.
- **문제와 원인:** 없음.
- **다음:** R1-D를 다시 측정한다.

## 2026-11-20 — `20261120T010411Z_SIM_lecture_hall_v1_r1d`

- **목적:** lifecycle 확인을 넣은 코드로 R1-D를 다시 측정한다(PR #5 리뷰 요청).
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:**
  - 측정 코드 `bc3a0f0`
  - 버전: `navfn_compare@b6b5e3a1039a`, `lecture_hall_real@4995e81c1fb1`, 차단 지도 `+R1-D1@c254d94b7898`·`+R1-D2@07dc060afa8c`, `lecture_hall_v1_r1d@a663bec775cf`
  - 환경: Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14), Windows 11 + WSL2. 예열 1회 + 30회.
- **이전 실험 대비 바꾼 조건:** 측정 전에 `map_server`·`planner_server`의 `active`를 확인한다. 요청·설정·지도·시나리오는 같다.
- **관찰:**
  - 측정 480회가 모두 기대와 일치했다. `GOAL_REJECTED`는 없었다.
  - 경로 길이는 `20261119T012513Z`와 소수 넷째 자리까지 같았다(R1-D1 차단 후 정방향 A* 12.0787 / Dijkstra 10.935 m).
  - R1-D2 차단 후는 두 설정 모두 0/30, `NO_VALID_PATH`였다.
  - `meta.json`의 `lifecycle_before_measuring`에 두 노드가 `active [3]`으로 기록됐다.
  - 같은 수정을 넣은 이전 코드(`acd8b7b`, 후속 PR 범위의 열이 포함된 코드)로 잰 `20261120T002730Z`도 480/480이었다. 그 결과는 후속 브랜치에 있다.
  - A가 Ubuntu 24.04 ARM64(UTM)에서 고친 코드를 실행해 `active`가 될 때까지 기다리는 것과 R1-D 480/480, `GOAL_REJECTED` 0건을 확인했다(A의 보고).
- **문제와 원인:** 없음.
- **다음:** 경로 품질 지표, 임시 Gazebo 주행 비교, Smac Planner 2D 비교는 후속 PR로 나눠 올린다.

## 2026-11-23 — 재현 명령 확인 (결과 보관 안 함)

- **목적:** PR #5 제출 전에 README의 재현 명령 두 개가 그대로 동작하고 저장된 결과표와 같은 값을 내는지 확인한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** 작업 트리(`5c8f54a` + 문서 수정), Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14), Windows 11 + WSL2. 시나리오마다 컨테이너를 새로 띄워 예열 1회 + 3회, `--out /tmp`.
- **이전 실험 대비 바꾼 조건:** 반복 횟수만 3회로 줄였다.
- **관찰:**
  - 기본 비교 16개, R1-D 16개 실행·플래너 조합 32개 모두 성공·실패 여부와 실패 사유가 저장된 결과(`20261118T061956Z`, `20261120T010411Z`)와 같았다. 평균 경로 길이 차이는 0.003 m 이내였다.
  - 두 실행 모두 `meta.json`에 `map_server`·`planner_server`가 `active [3]`으로 기록됐다.
- **문제와 원인:** 처음에는 한 컨테이너에서 두 시나리오를 연달아 실행했고, 두 번째 실행이 결과 없이 실패했다. 새 스택의 lifecycle manager가 `map_server` 활성화에 실패했다(로그: `Failed to change state for node: map_server`). 종료 중인 이전 스택과 겹친 것으로 보이며 더 분석하지 않았다. 컨테이너를 따로 띄우니 재현되지 않았다.
- **다음:** REPORT §9에 알려진 제한으로 적는다.

## 2026-12-28 — 접근 방향 표 시험 실행 (결과 보관 안 함)

- **목적:** 경로 기록(`paths.json`)과 `approach_report.py`가 실제 Nav2 결과에서 동작하는지 확인한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** 측정 코드 `d0a388d`, `navfn_compare_real_draft@733047cb9ce4`, `board_detour@b1f4a6f384fd`, Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14), Windows 11 + WSL2. 예열 1회 + 2회, `--out /tmp`.
- **이전 실험 대비 바꾼 조건:** 지도를 공개 강의실 SIM `board_detour`로, 설정을 D 실차 초안과 같은 값(`tolerance` 0.0, `allow_unknown` false, inflation 0.70 m)으로 바꿨다. 반환 경로를 저장한다.
- **관찰:**
  - 20구간 × 2설정 × 2회 = 80회 모두 성공했다. planner_server의 실제 파라미터가 설정 파일과 일치했다.
  - Dijkstra HOME → S1 3.3218 m, S1 → HOME 2.9729 m. A의 12월 17일 값(3.3212 m, 2.9729 m)과 1 mm 이내로 같다.
  - 최소 여유가 출발·도착 지점 자체에서 나오는 구간이 많았다(예: S2는 서랍장에서 0.50 m). 경로 도중의 좁은 곳이 가려진다.
- **문제와 원인:** 측정 이미지에는 `nav2_bringup`이 없어 기본 inflation 값을 그 안에서 확인할 수 없었다. 별도 이미지(`nav2_bringup` 1.3.14)의 `nav2_params.yaml`에서 global costmap `robot_radius` 0.22, inflation 0.70 m / 3.0을 확인했다.
- **다음:** 경로 양 끝을 뺀 여유 열을 추가하고 3개 지도를 측정한다.

## 2026-12-28 — `20261228T054306Z`·`054335Z`·`054404Z_SIM_classroom_sim_*`

- **목적:** 강의실 다섯 지점의 방향별 구간에서 A*와 Dijkstra의 성공률, 계획 거리, 계획 시간, 최소 여유, 마지막 접근 방향을 잰다. HOME → S1 우회, S2 → G1 좁은 통로, G2 주변 여유를 검토한다(12월 28일 멘토링 후속 지시).
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:**
  - 측정 코드 `57563cd`
  - 버전: `navfn_compare_real_draft@733047cb9ce4`, 지도 `r2_reference@1bf1a97030d2`·`board_detour@b1f4a6f384fd`·`board_wait@8d14d4593350`, 시나리오 `classroom_sim_r2_reference@31dd7ce73ae0`·`classroom_sim_board_detour@69928510f1be`·`classroom_sim_board_wait@f1511c310631`
  - 지도와 지점은 공개 강의실 SIM(`experiments/classroom_sim/2026-12-14/planning`)의 값이다. 실측 지도가 아니다.
  - 환경: Docker `amr-path-planner-bench:jazzy` (ROS 2 Jazzy, Nav2 1.3.14), Windows 11 + WSL2. 지도마다 컨테이너를 새로 띄워 예열 1회 + 30회.
- **이전 실험 대비 바꾼 조건:** 반복 30회, 지도 3종. 경로 양 끝 0.50 m를 뺀 여유 열을 추가했다.
- **관찰:**
  - 3,600회 모두 성공했고 `path_end_error`는 모두 0이었다.
  - 계획 거리는 60구간 중 52구간에서 5 cm 이내로 같았다. 8구간은 A*가 길었다(최대 +0.35 m, `board_detour` S1 → HOME). Dijkstra가 5 cm 넘게 긴 구간은 없었다.
  - `board_detour` HOME ↔ S1: Dijkstra는 갈 때 보드 아래(3.3218 m), 올 때 보드 위(2.9729 m)로 돌았다. A*는 두 방향 모두 아래(3.5524 m, 3.3210 m)였다.
  - 계획 시간 중앙값: A* 0.10~0.39 ms, Dijkstra 0.12~0.33 ms.
  - 구간 중간 차체 여유 최솟값: `r2_reference` 0.52 m, `board_detour` 0.30 m, `board_wait` 0.25 m(G1 칸 입구).
  - 지점 주변 여유: S2 뒤 0.28 m, G2 오른쪽 0.58 m, `board_wait`의 G1 뒤 0.03 m.
  - 모의 지점의 yaw가 모두 0이어서 Dijkstra 60구간 중 37구간이 도착 후 90° 넘게 돌아야 한다.
  - 구간·설정 조합 120개 중 9개에서 경로 점이 두 가지로 기록됐다(예열 포함). 측정 30회의 길이는 같았다.
- **문제와 원인:** 경로 그림이 지도 칸마다 사각형을 하나씩 그려 장당 약 140 KB였다. 같은 줄의 연속된 칸을 하나로 묶도록 고쳐(`dbcf814`) 그림만 다시 만들었다(장당 약 30 KB). 표(`approach.md`·`approach.csv`·`goal_sides.csv`)는 바이트 단위로 같았다.
- **다음:** 검토 내용과 D 전달 제안을 `CLASSROOM_APPROACH.md`에 정리한다. 실측본을 받으면 같은 절차로 저장소 밖에서 잰다.

## 2026-12-28 — 실측본 절차 확인 (결과 보관 안 함)

- **목적:** A가 넘겨줄 `pair` 폴더 형식에서 측정과 표 생성이 저장소 밖 출력만으로 끝나는지 확인한다.
- **실행 모드:** SIM (planner-only, Gazebo 미사용)
- **조건:** 작업 트리(`57563cd` + 문서), `prepare_pair --sim-example`로 `/tmp`에 만든 `pair` 폴더(공개 `board_detour`, HOME·S1). Pillow가 필요해 로컬 이미지 `amr-sim:jazzy`(Nav2 1.3.14)에서 실행했다. 예열 1회 + 3회, `--out /tmp`.
- **이전 실험 대비 바꾼 조건:** 시나리오와 지도 사본을 저장소 밖 폴더에서 읽고 `approach_report.py --scenarios`로 그 시나리오를 지정했다.
- **관찰:** HOME ↔ S1 두 구간의 `approach.md`·`approach.csv`·`goal_sides.csv`·`paths.json`과 그림 2장이 `/tmp`에 생겼다.
- **문제와 원인:** 없음.
- **다음:** 실측본 수령을 기다린다.
