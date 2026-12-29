# 20261229T031657Z_SIM_classroom_sim_board_detour_box

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `board_detour@b1f4a6f384fd` / scenario_version: `classroom_sim_board_detour_box@46430bb18811`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).
- 차단 지도 `BOX-HOME-S1-LOW` (`:blocked` 실행): `board_detour+BOX-HOME-S1-LOW@f317adc30126`, 상자 [[2.8, 1.3, 0.4, 0.4, 0.0]]
- 차단 지도 `BOX-HOME-S1-HIGH` (`:blocked` 실행): `board_detour+BOX-HOME-S1-HIGH@1dd9e71796e3`, 상자 [[2.825, 3.45, 0.4, 0.4, 0.0]]

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BOX-HOME-S1-LOW:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 3.3218 | 0.0 | 0.33 | 0.925 | 8.0145 | - |
| BOX-HOME-S1-LOW:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 3.5524 | 0.0 | 0.314 | 0.407 | 8.569 | - |
| BOX-HOME-S1-LOW:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 2.9729 | 0.0 | 0.2625 | 0.403 | 7.4675 | - |
| BOX-HOME-S1-LOW:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 3.321 | 0.0 | 0.316 | 0.517 | 8.3965 | - |
| BOX-HOME-S1-HIGH:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 2.9729 | 0.0 | 0.261 | 0.43 | 8.0095 | - |
| BOX-HOME-S1-HIGH:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.321 | 0.0 | 0.3405 | 0.514 | 8.915 | - |
| BOX-HOME-S1-HIGH:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 3.3218 | 0.0 | 0.3315 | 0.461 | 8.491 | - |
| BOX-HOME-S1-HIGH:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.5524 | 0.0 | 0.3105 | 0.46 | 8.3205 | - |
| BOX-HOME-S1-LOW:fwd:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 3.0396 | 0.0 | 0.2505 | 0.404 | 14.037 | - |
| BOX-HOME-S1-LOW:fwd:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.5379 | 0.0 | 0.349 | 0.451 | 14.137 | - |
| BOX-HOME-S1-LOW:rev:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 2.9729 | 0.0 | 0.2175 | 0.364 | 13.0305 | - |
| BOX-HOME-S1-LOW:rev:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.0494 | 0.0 | 0.2735 | 0.372 | 14.4055 | - |
| BOX-HOME-S1-HIGH:fwd:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 3.4725 | 0.0 | 0.267 | 0.37 | 18.141 | - |
| BOX-HOME-S1-HIGH:fwd:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.321 | 0.0 | 0.271 | 0.35 | 17.2865 | - |
| BOX-HOME-S1-HIGH:rev:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 3.3218 | 0.0001 | 0.268 | 0.37 | 18.002 | - |
| BOX-HOME-S1-HIGH:rev:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.5524 | 0.0001 | 0.2815 | 0.401 | 18.9545 | - |
