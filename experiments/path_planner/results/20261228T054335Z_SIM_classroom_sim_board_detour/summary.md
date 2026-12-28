# 20261228T054335Z_SIM_classroom_sim_board_detour

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `board_detour@b1f4a6f384fd` / scenario_version: `classroom_sim_board_detour@69928510f1be`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| HOME-S1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.3218 | 0.0 | 0.269 | 0.528 | 15.8385 | - |
| HOME-S1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.5524 | 0.0 | 0.279 | 0.37 | 15.869 | - |
| HOME-S1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.9729 | 0.0 | 0.2415 | 0.375 | 14.722 | - |
| HOME-S1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.321 | 0.0 | 0.2875 | 0.381 | 16.864 | - |
| HOME-S2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.6129 | 0.0 | 0.139 | 0.233 | 11.458 | - |
| HOME-S2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.6185 | 0.0 | 0.108 | 0.197 | 9.7495 | - |
| HOME-S2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.6277 | 0.0 | 0.152 | 0.285 | 13.667 | - |
| HOME-S2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.6229 | 0.0 | 0.1335 | 0.212 | 11.7175 | - |
| HOME-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.7674 | 0.0 | 0.2915 | 0.424 | 14.769 | - |
| HOME-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.7883 | 0.0 | 0.1985 | 0.345 | 14.4955 | - |
| HOME-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 2.7112 | 0.0 | 0.205 | 0.301 | 14.33 | - |
| HOME-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 2.6991 | 0.0 | 0.2495 | 0.408 | 15.6405 | - |
| HOME-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.7585 | 0.0 | 0.139 | 0.293 | 12.8405 | - |
| HOME-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.7726 | 0.0 | 0.109 | 0.22 | 10.9595 | - |
| HOME-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.7653 | 0.0 | 0.173 | 0.274 | 13.563 | - |
| HOME-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.771 | 0.0 | 0.1345 | 0.303 | 12.2155 | - |
| S1-S2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.8067 | 0.0 | 0.3 | 0.47 | 15.7885 | - |
| S1-S2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.8069 | 0.0 | 0.2815 | 0.394 | 15.427 | - |
| S1-S2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.7979 | 0.0 | 0.2485 | 0.338 | 15.836 | - |
| S1-S2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.8432 | 0.0 | 0.273 | 0.432 | 16.4995 | - |
| S1-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3202 | 0.0 | 0.1425 | 0.257 | 11.809 | - |
| S1-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.3184 | 0.0 | 0.1045 | 0.189 | 9.344 | - |
| S1-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3083 | 0.0 | 0.1265 | 0.218 | 12.9755 | - |
| S1-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.3018 | 0.0 | 0.0975 | 0.169 | 10.51 | - |
| S1-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.2493 | 0.0 | 0.257 | 0.435 | 16.4615 | - |
| S1-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.2449 | 0.0 | 0.2105 | 0.291 | 14.685 | - |
| S1-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 3.265 | 0.0 | 0.2455 | 0.49 | 15.268 | - |
| S1-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 3.2981 | 0.0 | 0.2515 | 0.443 | 16.753 | - |
| S2-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.9476 | 0.0 | 0.2965 | 0.408 | 17.6945 | - |
| S2-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 5.0433 | 0.0 | 0.299 | 0.374 | 16.453 | - |
| S2-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.939 | 0.0 | 0.2925 | 0.462 | 16.633 | - |
| S2-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.9552 | 0.0 | 0.2955 | 0.394 | 17.2035 | - |
| S2-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3741 | 0.0 | 0.1305 | 0.208 | 11.1605 | - |
| S2-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.342 | 0.0 | 0.1035 | 0.147 | 15.1435 | - |
| S2-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 1.3402 | 0.0 | 0.158 | 0.241 | 12.2875 | - |
| S2-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 1.341 | 0.0 | 0.1105 | 0.187 | 10.338 | - |
| G1-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.3781 | 0.0 | 0.268 | 0.476 | 16.4145 | - |
| G1-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.3748 | 0.0 | 0.249 | 0.348 | 16.45 | - |
| G1-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 4.4149 | 0.0 | 0.3095 | 0.457 | 17.1415 | - |
| G1-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 4.4997 | 0.0 | 0.279 | 0.452 | 17.9805 | - |
