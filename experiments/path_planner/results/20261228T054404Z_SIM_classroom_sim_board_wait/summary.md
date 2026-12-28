# 20261228T054404Z_SIM_classroom_sim_board_wait

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `board_wait@8d14d4593350` / scenario_version: `classroom_sim_board_wait@f1511c310631`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| HOME-S1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.2527 | 0.0 | 0.1365 | 0.292 | 11.38 | - |
| HOME-S1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.2527 | 0.0 | 0.1 | 0.192 | 10.212 | - |
| HOME-S1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.2914 | 0.0 | 0.1315 | 0.182 | 15.9065 | - |
| HOME-S1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.2914 | 0.0 | 0.109 | 0.19 | 10.728 | - |
| HOME-S2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.6532 | 0.0 | 0.2065 | 0.283 | 15.841 | - |
| HOME-S2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.6586 | 0.0 | 0.117 | 0.189 | 12.1695 | - |
| HOME-S2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.7086 | 0.0 | 0.1655 | 0.308 | 10.875 | - |
| HOME-S2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7132 | 0.0 | 0.12 | 0.168 | 15.124 | - |
| HOME-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.9949 | 0.0 | 0.276 | 0.409 | 17.3185 | - |
| HOME-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.0987 | 0.0 | 0.2765 | 0.467 | 17.9615 | - |
| HOME-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.0038 | 0.0 | 0.219 | 0.304 | 17.559 | - |
| HOME-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.9729 | 0.0 | 0.139 | 0.317 | 12.133 | - |
| HOME-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.782 | 0.0 | 0.1955 | 0.294 | 16.0725 | - |
| HOME-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7819 | 0.0 | 0.112 | 0.172 | 13.4295 | - |
| HOME-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.8223 | 0.0 | 0.1665 | 0.24 | 16.1285 | - |
| HOME-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.8223 | 0.0 | 0.1185 | 0.225 | 13.995 | - |
| S1-S2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.7287 | 0.0 | 0.234 | 0.358 | 17.3215 | - |
| S1-S2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.7191 | 0.0 | 0.128 | 0.231 | 13.913 | - |
| S1-S2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.7376 | 0.0 | 0.2055 | 0.278 | 17.1625 | - |
| S1-S2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.8622 | 0.0 | 0.1195 | 0.276 | 11.433 | - |
| S1-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.7523 | 0.0 | 0.218 | 0.313 | 16.5915 | - |
| S1-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7113 | 0.0 | 0.21 | 0.307 | 16.0595 | - |
| S1-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.7324 | 0.0 | 0.132 | 0.266 | 12.602 | - |
| S1-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7622 | 0.0 | 0.1165 | 0.211 | 10.8245 | - |
| S1-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.5769 | 0.0 | 0.2325 | 0.498 | 16.951 | - |
| S1-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.578 | 0.0 | 0.136 | 0.253 | 17.1025 | - |
| S1-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.5746 | 0.0 | 0.194 | 0.307 | 17.078 | - |
| S1-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.5743 | 0.0 | 0.134 | 0.265 | 16.8295 | - |
| S2-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.4419 | 0.0 | 0.275 | 0.589 | 18.773 | - |
| S2-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.4984 | 0.0 | 0.389 | 0.518 | 18.5085 | - |
| S2-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.4382 | 0.0 | 0.3285 | 0.493 | 18.174 | - |
| S2-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.454 | 0.0 | 0.2045 | 0.32 | 18.4825 | - |
| S2-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3741 | 0.0 | 0.127 | 0.19 | 14.567 | - |
| S2-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.342 | 0.0 | 0.102 | 0.152 | 11.264 | - |
| S2-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3402 | 0.0 | 0.147 | 0.33 | 16.344 | - |
| S2-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.341 | 0.0 | 0.1225 | 0.22 | 13.0385 | - |
| G1-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.2536 | 0.0 | 0.2775 | 0.419 | 18.5425 | - |
| G1-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.2656 | 0.0 | 0.194 | 0.336 | 16.5765 | - |
| G1-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.2675 | 0.0 | 0.2815 | 0.428 | 18.493 | - |
| G1-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.2975 | 0.0 | 0.341 | 0.529 | 18.1485 | - |
