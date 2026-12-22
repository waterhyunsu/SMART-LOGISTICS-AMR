# MOVEIT 연구 결과 색인

주행 자료 2026-12-14 · LiDAR 자료 2026-12-21 · ROS 2 Jazzy · Nav2 · TurtleBot3 · 아래 주행 실험은 SIM이다.

**강의실 통합 시험의 기준은 NavFn Dijkstra와 MPPI 0.8 m다.** 교통약자 이동지원에서 장애물과의 간격과 복구 빈도를 주행 시간보다 우선했다. 공항에서 가방이 갑자기 나타난 장면은 이 판단의 근거다. 움직이는 물체가 통로를 가로지른 강의실 ④는 미통과다. 실차의 보행자 대응, 정차 정밀도와 자동 후진을 검증하지 않았다.

## 어떤 자료를 볼까?

[재조립 전 검증과 다음 실차 확인](FIELD_HANDOFF.md) · [Nav2 연속 명령과 단절 후 잠금 SIM](nav2_guard_sim/README.md)

| 질문 | 먼저 볼 기록 | 해석 범위 |
|---|---|---|
| A*와 Dijkstra 중 무엇을 썼나? | [B의 NavFn 보고서](path_planner/REPORT.md) · [후속 비교 원본](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/blob/f586dabbc66072257d77f4aec8e84ba1aa864e83/experiments/path_planner/REPORT.md) · [강의실 계획 148행](classroom_sim/2026-12-14/planning/results/navfn_paths.csv) | 같은 NavFn의 `use_astar` 비교와 후속 Smac 2D 비교를 구분한다. |
| 주문 순서로 얼마나 줄었나? | [공항 FIFO와 최적화](airport_sim/results/README.md) · [강의실 두 주문 예제](classroom_sim/2026-12-14/planning/results/two_order_example.csv) | 공항은 Gazebo 이동 기록도 포함한다. 강의실 예제는 계획 비용이다. |
| RPP가 빠른데 왜 MPPI인가? | [공항 144회](airport_sim/controller_data/dynamic/data/rolling/trials.csv) · [강의실 ②](classroom_sim/2026-12-14/README.md#detour) | 환경과 제어기 설정이 다르다. |
| 0.8 m의 의미와 실제 오차는? | [MPPI 30행](classroom_sim/2026-12-14/detour/detour_trials.csv) · [S1 정차 좌표](classroom_sim/2026-12-14/detour/t08_stop.csv) | 두 critic의 전환 거리다. 기본 도착 허용치는 0.25 m다. |
| 정지 후 재개와 횡단은 성공했나? | [공항 대기·재개 #39](airport_sim/obstacle_wait/README.md) · [강의실 ③](classroom_sim/2026-12-14/gate/gate_trials.csv) · [④](classroom_sim/2026-12-14/crossing/crossing04_trials.csv) | ③에서 원래 목표 도착 10/10, ④에서 1/3. |
| 관제부터 HOME까지 연결됐나? | [강의실 통합 시험](classroom_sim/2026-12-14/README.md#mission) · [공항 시나리오](airport_sim/README.md) · [웹 연동](../ros2_ws/src/mission_manager/WEB_SIM.md) · [두 칸 인계 시험](slot_lab/README.md) | 강의실 두 시나리오는 별도 통합 사본에서 로컬 HTTP로 각 1회 실행했다. |
| 상판 기둥에 가려진 장애물을 어떻게 확인했나? | [A · 고정 음영 탐지와 재관측](lidar_occlusion/) | 13개 정지 SIM 장면에서 재관측 각도를 선택했다. 실차 회전은 미검증이다. |
| 다음 단계의 검증 범위는? | [SIM → REAL](../docs/SIM_TO_REAL.md) · [정지 점검 및 재승인 PR](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/pull/33) · [현장 화면 PR](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/pull/37) | PR별 시험 범위와 공통 브랜치 적용 여부는 따로 확인한다. |

[강의실 ①~④와 관제 기록 전체](classroom_sim/2026-12-14/README.md) · [데이터 목록과 SHA-256](evidence_manifest.csv)

## 전역 경로와 방문 순서

- **B · 전역 경로** — 초기 R1-D1 차단 후 정방향에서 NavFn A*의 계획 경로는 12.08 m, Dijkstra는 10.94 m였다. 역방향은 각각 10.83 m와 10.85 m였다. [후속 시험](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/blob/f586dabbc66072257d77f4aec8e84ba1aa864e83/experiments/path_planner/REPORT.md)의 두 후보 주행은 A* 47/50, Dijkstra 50/50 도착했다. 별도 세 후보 주행은 A* 46/50, Dijkstra 46/50, Smac 2D 43/50이었다. 임시 지도와 설정에서 얻은 결과다.
- **C · 방문 순서** — [공항 4+1 주문](airport_sim/results/legs.csv)에서 FIFO와 비용 기반 최적화의 공차 주행은 각각 104.55 m, 22.99 m였다. 정책별 한 번씩 시험했고 가상 적재 상한은 4개였다. 두 칸 시제품에 같은 감소율을 적용할 수 없다.
- **A · 적용 시점** — 강의실 [추가 주문 기록](classroom_sim/2026-12-14/mission/run76-summary.json)에서 G1 이동 중 들어온 요청은 현재 목표를 유지하고 G1 인계 뒤 계획 v2로 반영했다. 장애물 앞에서 같은 목표의 경로를 다시 찾는 동작과 구분한다.

## 공항에서의 지역 주행 제어

공항 자료는 [연구 브랜치의 고정 커밋](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/tree/63b7fe55a40c3ad5b8709a2f1fd56f0afd717471/experiments/controller)에서 가져왔다. 이 디렉터리의 `airport_sim/controller_data/`에는 해당 커밋의 결과 CSV를 원본 그대로 보관한다. 실험 코드·전체 궤적과 당시의 해석은 고정 커밋에서 확인할 수 있다.

1. **정적 Gazebo** — [본시험 15회, 구간 75개](airport_sim/controller_data/results/metrics.csv)에서 모두 도착했다. 그중 HOME → S4 → G8 → HOME의 평균 시간은 DWB 64.65초, RPP 60.65초, MPPI 91.81초였다. [당시 설정](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/blob/63b7fe55a40c3ad5b8709a2f1fd56f0afd717471/experiments/controller/README.md)에서 MPPI의 긴 후진도 관측됐다. [실험 목록](airport_sim/controller_data/results/manifest.csv)의 pilot은 본시험에서 제외한다.
2. **2D 모형** — 실제 제어기 플러그인에 물체의 정답 좌표를 제공했다. [기본 210](airport_sim/controller_data/dynamic/data/plugins/summary.csv) · [대기 60](airport_sim/controller_data/dynamic/data/yield/summary.csv) · [대조 70](airport_sim/controller_data/dynamic/data/control/summary.csv) · [Frenet 결합 70](airport_sim/controller_data/dynamic/data/hybrid/summary.csv) · [돌발 30](airport_sim/controller_data/dynamic/data/r3-s8/summary.csv) · [결합 10](airport_sim/controller_data/dynamic/data/r3-s8-h/summary.csv) · [정지 후 갱신 10](airport_sim/controller_data/dynamic/data/replan/summary.csv). 시드를 재사용한 단계가 있다. [별도 Gazebo 교차 확인 11회](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/blob/63b7fe55a40c3ad5b8709a2f1fd56f0afd717471/experiments/controller/dynamic/README.md)와 분리해서 본다.
3. **Gazebo 주행 중 경로 생성 144회** — 같은 위치에서 세 방식을 비교했다. S2 사전 배치 12곳과 S8 돌발 배치 36곳이다. S8은 출발 요청 약 2초 뒤 통로에 나타나 그 자리에 머무른 원통이다. 아래 표는 S8만 집계했다.

| S8 방식 | 도착 | 평균 시간 | 평균 주행 | 평균 최소 간격 | 평균 도착 오차 | 복구 발생 주행 / 복구 총횟수 |
|---|---:|---:|---:|---:|---:|---:|
| RPP | 36/36 | 14.00초 | 4.67 m | 32.7 cm | 15.1 cm | 28 / 46 |
| MPPI | 36/36 | 16.31초 | 4.80 m | 51.1 cm | 12.0 cm | 0 / 0 |
| RPP + Frenet (FOT) | 36/36 | 13.45초 | 4.63 m | 31.5 cm | 14.4 cm | 17 / 37 |

[집계](airport_sim/controller_data/dynamic/data/rolling/summary.csv) · [실험 방법](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/blob/63b7fe55a40c3ad5b8709a2f1fd56f0afd717471/experiments/controller/dynamic/data/rolling/README.md)

간격은 각 주행에서 관측한 최소 중심 거리에서 로봇 22 cm와 가방 20 cm를 뺀 뒤 평균한 값이다. RPP보다 MPPI가 평균 2.315초 더 걸렸고 간격은 18.4 cm 더 컸다. FOT 조건에서 실제 우회 경로가 선택된 주행은 16/36이었다. 공항 기록을 강의실의 MPPI 0.8 m 설정 결과로 인용하지 않는다.

## 데이터를 다시 읽을 때

- 수치를 인용할 때 환경, 시나리오, 제어기 설정, 표본 수와 원본 경로를 함께 남긴다. 계획 거리, 피드백 위치, 월드 궤적의 이동 거리와 최종 위치는 측정 기준이 다르다.
- [파일 목록](evidence_manifest.csv)의 상대 경로는 이 문서 기준이다. 목록은 이번에 모은 데이터 파일만 다룬다. 같은 회차의 요약, 파생표, 궤적 행을 서로 다른 주행으로 합산하지 않는다.
- 실차 승인이나 배포 설정 변경은 이 기록의 범위 밖이다. 공식 지도와 실물 부착물, 제동거리, 사람과의 간격은 현장 검증이 남아 있다.
