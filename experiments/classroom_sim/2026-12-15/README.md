# 강의실 ② · 관제 주문부터 HOME 복귀까지

2026-12-15 · MOVEIT 통합 점검 · [시험한 코드 e9648b6](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/tree/e9648b6bf05bba9a073808d09443b282e9055fb2) · **SIM 전용**

**네 회차 모두 HOME에 복귀했다. S1에서는 네 번 모두 Nav2가 성공을 보고했지만 정차한 로봇 중심은 목표에서 26.23~33.72 cm 떨어져 있었다.** 관제에서 미션 완료와 정차 위치를 구분해 검토한다. 제어기 선정과 허용치는 유지했다.

| 회차별 월드 궤적 | 인계 | SIM 경과 | 이동 거리 | S1 정차 오차 | 진행 실패 로그 | HOME 오차 |
|---|---:|---:|---:|---:|---:|---:|
| [단일 주문](single.csv) | 2건 | 91.526 s | 7.187 m | 33.72 cm | 4건 | 19.98 cm |
| [추가 주문](added.csv) | 4건 | 76.599 s | 12.739 m | 31.75 cm | 0건 | 13.73 cm |
| [단일 주문 · 위치 대조](single_obs.csv) | 2건 | 49.281 s | 7.238 m | 27.83 cm | 0건 | 19.52 cm |
| [추가 주문 · 위치 대조](added_obs.csv) | 4건 | 77.065 s | 12.878 m | 26.23 cm | 0건 | 14.62 cm |

[회차별 집계](runs.csv) · [목표 16건](arrivals.csv) · [Nav2 이벤트 발췌](events.csv) · [위치 피드백 대조 8건](feedback.csv)

16개 목표 모두 Nav2가 성공을 보고했다. 성공 관측 0.90초 뒤에 가장 가까운 월드 표본을 대조했다. 위치 오차가 25 cm 이내인 목표는 12/16이었고, [목표 방향](../2026-12-14/planning/waypoints.yaml#L5)과의 차이도 0.25 rad 이내인 목표는 11/16이었다. [추가 주문 · 위치 대조의 G2](added_obs.csv#L2193)는 위치 오차 11.83 cm, 방향 오차 0.2527 rad였다.

## S1에서 먼저 볼 것

S1 목표는 (3.45, 2.35) m다. 첫 단일 주문은 한 번의 S1 목표 안에서 `Failed to make progress`와 FollowPath 중단이 네 번씩 기록됐다. 로컬 비용 지도 초기화 요청 3건, 전역 초기화 요청 1건, 회전 완료 1건 뒤 같은 NavigateToPose 목표가 성공했다. 진행 실패 로그를 목표 실패나 복구 횟수로 세지 않는다. 네 회차 모두 S1 주행 시작부터 성공 관측까지 25 cm 이내에 들어온 월드 표본은 없었다. 회차별 최소 거리는 26.16~31.31 cm였다.

뒤의 두 회차에서는 같은 목표 ID의 Nav2 위치 피드백을 추가로 구독했다. S1의 마지막 피드백 두 건은 각각 성공 관측 43 ms, 51 ms 전이었다. 아래 표는 각각 피드백과 시각이 일치한 월드 표본을 썼다. 위 표는 성공 관측 후 정차한 시점이다.

| S1 목표까지의 거리 | Nav2 피드백 | 같은 시각 월드 | 두 위치 사이 거리 |
|---|---:|---:|---:|
| 단일 주문 · 위치 대조 | 22.04 cm | 27.96 cm | 7.33 cm |
| 추가 주문 · 위치 대조 | 21.37 cm | 26.35 cm | 7.54 cm |

- XY 허용치 0.25 m는 Nav2 설정값이다. Gazebo 월드에서 같은 거리 이내에 멈췄다는 보장은 없다. 두 위치 사이 거리는 두 좌표의 유클리드 거리다.
- [미확인] 추정, 제어, 시간차의 기여도는 분리하지 않았다. 마지막 피드백이 내부 도착 판정에 사용된 좌표라고 단정할 수 없다. 다음 점검에서는 같은 시각의 map → odom → base 변환과 목표·피드백·외부 관측을 대조할 수 있게 기록한다.
- [D의 지도 파일 검사](../../classroom_prep/map/README.md)는 파일과 좌표 적합성만 확인한다. 정식 지도, 정차 정밀도, 실차 주행은 별도 확인이 필요하다.

## 주문과 계획 전환

- E의 로컬 HTTP API로 주문 및 인계를 요청했다. A·E의 새 DB, D의 송신·수락·성공 ID, Nav2의 실행·성공 상태와 인계 순서를 대조했다. 센서 없는 조건에서 인계 응답을 받았으며 가방 센서와 모바일 입력은 이 시험의 범위에서 제외했다.
- 단일 주문은 S1 → G1 → HOME이다. 추가 주문은 G1으로 가는 중 S2 → G2를 요청했다. 두 회차 모두 G1을 유지한 채 `deferred`를 확인했고, G1 인계 응답 이후 계획 2에서 S2 → G2 → HOME으로 이어졌다.
- 추가 주문의 요청 → 보류 관측 → G1 인계 응답 → 계획 2 첫 관측 시각은 각각 33.572 → 33.809 → 42.262 → 42.269 s, 32.422 → 32.661 → 40.885 → 40.890 s다. 상태 조회 시각으로 내부 처리 지연을 추정하지 않는다.
- C가 사용하는 Nav2 계획 비용은 5개 지점의 방향별 20쌍 모두 매 회차 새로 구했다. 응답의 점열 길이와 비용표, 스냅샷 해시를 대조했다. 각 회차의 `cost_revision`은 [집계표](runs.csv)에 있다. 이 표의 이동 거리는 월드 궤적으로 측정했다.

## 입력과 기록 기준

- Ubuntu 24.04 ARM64 · ROS 2 Jazzy · Gazebo Harmonic · 로컬 전용 ROS 도메인과 Gazebo 파티션 · 매번 새 월드 · 시드 6101. 같은 시드여도 위치 추정과 제어의 실행 시점은 달라진다. 소수의 점검 기록으로 성공률이나 주문별 소요 시간의 우열을 판단하지 않는다.
- [② 지도](../2026-12-14/planning/maps/board_detour.yaml) · [지점](../2026-12-14/planning/waypoints.yaml) · [기존 조건과 측정 기록](../2026-12-14/README.md). 이전 날짜의 주행과 구분한다. 보드는 X 2.80~2.85 m, Y 1.90~2.80 m다. 시뮬레이터와 지도의 (0, 0)은 일치한다.
- NavFn Dijkstra(`use_astar=false`), MPPI t08. GoalCritic·PathFollowCritic의 `threshold_to_consider`는 각각 0.8 m다. 보행자 이격 거리로 쓰는 값이 아니다. 도착 허용치는 XY 0.25 m, yaw 0.25 rad다.
- `runs.csv`의 시간은 실행 요청 응답부터 완료를 관측할 때까지의 SIM 시간이다. 이동 거리는 같은 시작부터 완료 관측 0.90초 후까지 `/classroom/world_odom`의 연속 XY 표본 거리를 더했다. 궤적의 위치는 m, 방향은 rad다. 제어 주기 경고도 회차별로 남겼다.
- `arrivals.csv`는 성공 관측 0.90초 후에 가장 가까운 표본을 쓴다. `min_during_nav_cm`은 실행~성공 사이 표본의 최소 목표 거리, `drift_cm`은 성공 0.70초 후와 1.10초 후 두 표본 사이 거리다. HOME에는 인계가 없다.
- `feedback.csv`는 동일 목표의 성공 관측 직전 0.30초 이내 가장 최근 map 프레임 피드백과 0.05초 이내 가장 가까운 월드 표본을 짝지었다. `recoveries`는 해당 피드백의 누적 보고값이다. **`events.csv`의 시간만** 각 목표 시작 로그를 0으로 둔 시스템 경과 시간이다. SIM 시간과 섞지 않는다.
- 첫 준비 시도 한 번은 관제의 초기 연결 전에 시험 클라이언트가 상태를 읽어 목표 전송 전에 종료됐다. 별도 로컬 시험 클라이언트가 첫 연결을 기다리도록 조정했다. 이 폴더에는 완료한 네 회차의 수치와 이벤트만 담았다. 실행기와 DB는 포함하지 않았다.

## 오프라인 재계산

저장소 루트에서 다음 코드를 Python 3으로 실행한다. ROS와 기체 연결은 필요 없다.

```python
import csv, math
from pathlib import Path
p = Path("experiments/classroom_sim/2026-12-15")

def read(name):
    with (p / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))

for case in read("runs"):
    key = case["case"]
    a, b = float(case["run_response_s"]), float(case["completed_s"])
    trace = [(float(r["sim_s"]), float(r["x_m"]), float(r["y_m"])) for r in read(key)]
    points = [r[1:] for r in trace if a <= r[0] <= b + .9]
    length = sum(map(math.dist, points, points[1:]))
    assert abs(length - float(case["distance_m"])) < .0001
    for g in read("arrivals"):
        if g["case"] != key:
            continue
        t = float(g["nav_success_s"]) + .9
        sample = min(trace, key=lambda r: abs(r[0] - t))
        error = 100 * math.dist(sample[1:], (float(g["goal_x_m"]), float(g["goal_y_m"])))
        assert abs(sample[0] - t) <= .05 and abs(error - float(g["error_cm"])) < .001
        if g["goal"] == "S1":
            print(key, round(length, 3), "m / S1", round(error, 2), "cm")
```
