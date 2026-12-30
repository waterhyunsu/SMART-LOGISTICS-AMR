# 20261230T013037Z_SIM_classroom_sim_r2_reference_f75

- run_mode: **SIM** (planner-only, Gazebo 미사용. D 실차 초안과 같은 플래너·costmap 조건)
- config_version: `navfn_compare_real_draft@733047cb9ce4` / map_version: `r2_reference@1bf1a97030d2` / scenario_version: `classroom_sim_r2_reference_f75@7cd0ce203f7e`
- repeat 30 (+ warmup 1, excluded) / ROS jazzy / nav2_planner 1.3.14
- planned_distance 는 계획 경로 길이(m)이며 실제 주행 거리가 아니다. planning_time 은 planner_server 가 보고한 값(ms).

| 실행 | 기대 | 플래너 | 성공 | 기대 일치 | 상자 자리 통과 | 경로 길이 평균 (m) | 표준편차 | 계획 시간 중앙값 (ms) | 최대 | 왕복 중앙값 (ms) | 실패 사유 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| HOME-F75:fwd | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 0.7527 | 0.0 | 0.103 | 0.268 | 3.218 | - |
| HOME-F75:fwd | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 0.7527 | 0.0 | 0.081 | 0.163 | 3.367 | - |
| HOME-F75:rev | success | NavFnDijkstra (dijkstra) | 30/30 | 30/30 | - | 0.7914 | 0.0 | 0.1125 | 0.285 | 3.418 | - |
| HOME-F75:rev | success | NavFnAStar (astar) | 30/30 | 30/30 | - | 0.7914 | 0.0 | 0.0865 | 0.169 | 3.4065 | - |
