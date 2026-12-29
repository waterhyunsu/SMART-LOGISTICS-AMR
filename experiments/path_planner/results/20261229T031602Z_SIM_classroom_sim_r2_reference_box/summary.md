# 20261229T031602Z_SIM_classroom_sim_r2_reference_box

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `r2_reference@1bf1a97030d2` / scenario_version: `classroom_sim_r2_reference_box@8f1f63367172`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).
- 차단 지도 `BOX-HOME-S1` (`:blocked` 실행): `r2_reference+BOX-HOME-S1@9d4ddbd75b7d`, 상자 [[2.825, 2.35, 0.4, 0.4, 0.0]]
- 차단 지도 `BOX-S2-G1` (`:blocked` 실행): `r2_reference+BOX-S2-G1@5bd529d3b9cf`, 상자 [[2.58, 2.34, 0.4, 0.4, 0.0]]
- 차단 지도 `BOX-HOME-G2` (`:blocked` 실행): `r2_reference+BOX-HOME-G2@0701fe26b3d3`, 상자 [[1.89, 1.55, 0.4, 0.4, 0.0]]

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BOX-HOME-S1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 1.2527 | 0.0 | 0.1225 | 0.228 | 6.7065 | - |
| BOX-HOME-S1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 1.2527 | 0.0 | 0.101 | 0.158 | 5.604 | - |
| BOX-HOME-S1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 1.2914 | 0.0 | 0.1595 | 0.256 | 6.634 | - |
| BOX-HOME-S1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 1.2914 | 0.0 | 0.114 | 0.198 | 6.528 | - |
| BOX-S2-G1:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 3.8023 | 0.0 | 0.2815 | 0.429 | 9.8855 | - |
| BOX-S2-G1:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 3.7942 | 0.0 | 0.2135 | 0.359 | 9.1235 | - |
| BOX-S2-G1:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 3.7932 | 0.0 | 0.302 | 0.385 | 10.2225 | - |
| BOX-S2-G1:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 3.7964 | 0.0 | 0.226 | 0.33 | 9.6645 | - |
| BOX-HOME-G2:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 1.782 | 0.0 | 0.1995 | 0.277 | 8.848 | - |
| BOX-HOME-G2:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 1.7819 | 0.0 | 0.103 | 0.198 | 6.743 | - |
| BOX-HOME-G2:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 1.8223 | 0.0 | 0.1755 | 0.232 | 7.77 | - |
| BOX-HOME-G2:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 1.8223 | 0.0 | 0.1315 | 0.254 | 7.2225 | - |
| BOX-HOME-S1:fwd:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 2.6406 | 0.0 | 0.2795 | 0.412 | 15.6375 | - |
| BOX-HOME-S1:fwd:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.7083 | 0.0045 | 0.3445 | 0.498 | 16.549 | - |
| BOX-HOME-S1:rev:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 3.0375 | 0.0 | 0.2575 | 0.359 | 16.0865 | - |
| BOX-HOME-S1:rev:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.6499 | 0.0 | 0.339 | 0.462 | 16.9025 | - |
| BOX-S2-G1:fwd:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 4.8087 | 0.0002 | 0.272 | 0.426 | 20.372 | - |
| BOX-S2-G1:fwd:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 4.8859 | 0.0 | 0.254 | 0.353 | 20.5585 | - |
| BOX-S2-G1:rev:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 4.7779 | 0.0 | 0.26 | 0.4 | 22.276 | - |
| BOX-S2-G1:rev:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 4.8699 | 0.0 | 0.3005 | 0.413 | 20.54 | - |
| BOX-HOME-G2:fwd:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 2.6124 | 0.0 | 0.2845 | 0.411 | 18.859 | - |
| BOX-HOME-G2:fwd:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 2.8398 | 0.002 | 0.308 | 0.51 | 19.0935 | - |
| BOX-HOME-G2:rev:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 2.8998 | 0.0 | 0.185 | 0.285 | 17.4985 | - |
| BOX-HOME-G2:rev:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 3.0387 | 0.0 | 0.231 | 0.379 | 18.3095 | - |
