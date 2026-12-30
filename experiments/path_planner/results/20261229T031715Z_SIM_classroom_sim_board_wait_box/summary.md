# 20261229T031715Z_SIM_classroom_sim_board_wait_box

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `board_wait@8d14d4593350` / scenario_version: `classroom_sim_board_wait_box@6fae85bb8d37`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).
- 차단 지도 `BOX-S2-G1-SIDE` (`:blocked` 실행): `board_wait+BOX-S2-G1-SIDE@787a8fd10264`, 상자 [[4.65, 3.0, 0.4, 0.4, 0.0]]
- 차단 지도 `BOX-S2-G1-MID` (`:blocked` 실행): `board_wait+BOX-S2-G1-MID@b067b8bb72dc`, 상자 [[4.375, 3.0, 0.4, 0.4, 0.0]]
- 차단 지도 `BOX-HOME-G1-MID` (`:blocked` 실행): `board_wait+BOX-HOME-G1-MID@08651f9b81c9`, 상자 [[4.375, 3.0, 0.4, 0.4, 0.0]]

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| BOX-S2-G1-SIDE:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 4.4419 | 0.0 | 0.3495 | 0.563 | 10.8185 | - |
| BOX-S2-G1-SIDE:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 4.4984 | 0.0 | 0.4075 | 0.659 | 12.869 | - |
| BOX-S2-G1-SIDE:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 4.4382 | 0.0 | 0.355 | 0.598 | 12.402 | - |
| BOX-S2-G1-SIDE:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 4.454 | 0.0 | 0.2265 | 0.504 | 11.876 | - |
| BOX-S2-G1-MID:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 4.4382 | 0.0 | 0.364 | 0.569 | 12.119 | - |
| BOX-S2-G1-MID:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 4.454 | 0.0 | 0.233 | 0.53 | 11.73 | - |
| BOX-S2-G1-MID:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 4.4419 | 0.0 | 0.32 | 0.544 | 11.75 | - |
| BOX-S2-G1-MID:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 4.4984 | 0.0 | 0.424 | 0.522 | 12.6555 | - |
| BOX-HOME-G1-MID:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 2.9949 | 0.0 | 0.298 | 0.578 | 10.2445 | - |
| BOX-HOME-G1-MID:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 3.0987 | 0.0 | 0.293 | 0.519 | 10.5615 | - |
| BOX-HOME-G1-MID:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 30/30 | 3.0038 | 0.0 | 0.2445 | 0.431 | 9.9275 | - |
| BOX-HOME-G1-MID:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | 30/30 | 2.9729 | 0.0 | 0.1625 | 0.33 | 9.35 | - |
| BOX-S2-G1-SIDE:fwd:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 4.0852 | 0.0 | 0.295 | 0.361 | 17.838 | - |
| BOX-S2-G1-SIDE:fwd:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 4.1417 | 0.0 | 0.374 | 0.616 | 17.7035 | - |
| BOX-S2-G1-SIDE:rev:blocked | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | 0/30 | 4.0905 | 0.0 | 0.3745 | 0.514 | 18.475 | - |
| BOX-S2-G1-SIDE:rev:blocked | success | NavFnAStar (astar) | 30/30 | 30/30 | 0/30 | 4.0947 | 0.0 | 0.202 | 0.287 | 17.168 | - |
| BOX-S2-G1-MID:fwd:blocked | failure | NavFnDijkstra (dijkstra) | 0/30 | 30/30 | - | - | - | - | - | 13.0615 | NO_VALID_PATH |
| BOX-S2-G1-MID:fwd:blocked | failure | NavFnAStar (astar) | 0/30 | 30/30 | - | - | - | - | - | 12.793 | NO_VALID_PATH |
| BOX-S2-G1-MID:rev:blocked | failure | NavFnDijkstra (dijkstra) | 0/30 | 30/30 | - | - | - | - | - | 13.9455 | NO_VALID_PATH |
| BOX-S2-G1-MID:rev:blocked | failure | NavFnAStar (astar) | 0/30 | 30/30 | - | - | - | - | - | 13.4355 | NO_VALID_PATH |
| BOX-HOME-G1-MID:fwd:blocked | failure | NavFnDijkstra (dijkstra) | 0/30 | 30/30 | - | - | - | - | - | 12.405 | NO_VALID_PATH |
| BOX-HOME-G1-MID:fwd:blocked | failure | NavFnAStar (astar) | 0/30 | 30/30 | - | - | - | - | - | 12.2895 | NO_VALID_PATH |
| BOX-HOME-G1-MID:rev:blocked | failure | NavFnDijkstra (dijkstra) | 0/30 | 30/30 | - | - | - | - | - | 11.804 | NO_VALID_PATH |
| BOX-HOME-G1-MID:rev:blocked | failure | NavFnAStar (astar) | 0/30 | 30/30 | - | - | - | - | - | 11.4405 | NO_VALID_PATH |
