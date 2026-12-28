# 20261228T054306Z_SIM_classroom_sim_r2_reference

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `r2_reference@1bf1a97030d2` / scenario_version: `classroom_sim_r2_reference@31dd7ce73ae0`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| HOME-S1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.2527 | 0.0 | 0.132 | 0.237 | 10.4285 | - |
| HOME-S1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.2527 | 0.0 | 0.0985 | 0.206 | 10.9065 | - |
| HOME-S1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.2914 | 0.0 | 0.1625 | 0.364 | 14.136 | - |
| HOME-S1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.2914 | 0.0 | 0.098 | 0.35 | 8.7855 | - |
| HOME-S2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.6532 | 0.0 | 0.208 | 0.388 | 14.7 | - |
| HOME-S2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.6586 | 0.0 | 0.1135 | 0.217 | 9.881 | - |
| HOME-S2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.7086 | 0.0 | 0.1495 | 0.248 | 12.5695 | - |
| HOME-S2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7132 | 0.0 | 0.118 | 0.188 | 10.9775 | - |
| HOME-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.2378 | 0.0 | 0.244 | 0.355 | 14.92 | - |
| HOME-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.2484 | 0.0 | 0.1305 | 0.296 | 14.7075 | - |
| HOME-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.2783 | 0.0 | 0.177 | 0.329 | 14.833 | - |
| HOME-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.2795 | 0.0 | 0.1215 | 0.176 | 13.2575 | - |
| HOME-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.782 | 0.0 | 0.1905 | 0.293 | 14.727 | - |
| HOME-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7819 | 0.0 | 0.12 | 0.249 | 10.59 | - |
| HOME-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.8223 | 0.0 | 0.1825 | 0.264 | 13.4345 | - |
| HOME-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.8223 | 0.0 | 0.117 | 0.195 | 10.902 | - |
| S1-S2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.7287 | 0.0 | 0.269 | 0.425 | 16.023 | - |
| S1-S2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.7191 | 0.0 | 0.1175 | 0.201 | 10.638 | - |
| S1-S2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.7376 | 0.0 | 0.216 | 0.306 | 15.29 | - |
| S1-S2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.8622 | 0.0 | 0.119 | 0.215 | 13.414 | - |
| S1-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.2947 | 0.0 | 0.164 | 0.272 | 12.752 | - |
| S1-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.2946 | 0.0 | 0.113 | 0.207 | 9.939 | - |
| S1-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.296 | 0.0 | 0.1205 | 0.298 | 9.8305 | - |
| S1-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.296 | 0.0 | 0.102 | 0.269 | 10.1095 | - |
| S1-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.5769 | 0.0 | 0.2405 | 0.342 | 15.5195 | - |
| S1-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.578 | 0.0 | 0.1375 | 0.225 | 13.485 | - |
| S1-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.5746 | 0.0 | 0.2205 | 0.343 | 15.7285 | - |
| S1-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.5743 | 0.0 | 0.152 | 0.216 | 14.7665 | - |
| S2-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.8023 | 0.0 | 0.278 | 0.354 | 16.9165 | - |
| S2-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.7942 | 0.0 | 0.1625 | 0.25 | 15.44 | - |
| S2-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.7932 | 0.0 | 0.2455 | 0.419 | 16.579 | - |
| S2-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.7964 | 0.0 | 0.1855 | 0.302 | 16.338 | - |
| S2-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3741 | 0.0 | 0.13 | 0.243 | 12.156 | - |
| S2-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.342 | 0.0 | 0.1045 | 0.176 | 9.5715 | - |
| S2-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3402 | 0.0 | 0.156 | 0.264 | 14.5805 | - |
| S2-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.341 | 0.0 | 0.108 | 0.179 | 9.49 | - |
| G1-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.804 | 0.0 | 0.2515 | 0.382 | 16.6625 | - |
| G1-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.803 | 0.0 | 0.1595 | 0.243 | 14.9275 | - |
| G1-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.7903 | 0.0 | 0.2755 | 0.38 | 16.719 | - |
| G1-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.7917 | 0.0 | 0.1705 | 0.294 | 15.012 | - |
