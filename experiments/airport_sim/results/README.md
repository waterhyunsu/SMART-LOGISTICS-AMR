# MOVEIT 공항 SIM · 4건 접수 후 1건 추가

2026-11-24 · Ubuntu 24.04 ARM64 UTM · ROS 2 Jazzy · Gazebo Harmonic · TurtleBot3 Waffle

각 정책을 새로 시작한 동일 월드에서 한 번씩 실행했다. 양쪽 모두 수거·전달 인계 10회와 마지막 HOME 복귀를 완료했다. 두 방식의 빈 차 이동은 Gazebo 실측으로 81.56 m(78.0%) 차이가 났다.

| 방문 정책 | 계획 공차 | SIM 주행 공차 | 계획 총거리 | SIM 주행 총거리 | 최대 동시 적재 |
|---|---:|---:|---:|---:|---:|
| 접수 순서(FIFO) | 104.12 m | 104.55 m | 170.96 m | 171.31 m | 1개 |
| 비용 기반 최적화 | 22.98 m | 22.99 m | 97.51 m | 97.27 m | 4개 |

![같은 공항에서 두 방식의 주행 궤적. 주황색은 공차 구간이다.](trajectories.png)

## 주문과 인계

초기 주문은 S1→G5, S3→G1, S2→G6, S4→G8이다. 첫 전달 목표가 실행 중이고 해당 구간에서 로봇이 0.50 m 이상 움직였을 때 S2→G7을 접수했다. FIFO는 G5, 최적화는 G1이 해당 목표였다. 현재 목표의 UUID와 계획 1판을 유지하고 인계 확인 이후 2판을 적용했다. 각 정책에서 D의 송신 기록과 Nav2 성공 UUID가 11개씩 일치했다. 인계는 A의 호출 경계에서 실험용으로 주입했다.

- **접수 순서** · HOME → S1 → G5 → S3 → G1 → S2 → G6 → S4 → G8 → S2 → G7 → HOME
- **최적화** · HOME → S3 → S1 → G1 → S4 → S2 → S2 → G6 → G5 → G8 → G7 → HOME

연속 S2 방문은 서로 다른 두 주문의 수거다. 같은 좌표에서도 주문별로 인계를 확인했다. 두 정책 모두 가상 가방 4개가 상한이다. 접수 순서 기준선은 한 주문씩 완결하고, 최적화는 여러 가방을 함께 운반하므로 두 효과를 합친 비교다.

## 거리 계측과 재현

검증기는 각 단계의 UUID·목표 지점·순서를 D 송신 기록과 대조한다. 도착 오차는 해당 시각의 Gazebo 좌표와 비용표의 목표 좌표로 다시 계산하고, 주행 중 주문을 추가한 시점의 이동량도 같은 궤적으로 확인한다.

비용표 `nav2-v1-9ffe790fa7217683b59c8f88b94765c11d7bfd22ca7a89361872f1811bf112b6`의 방향별 경로 156개가 모두 도달 가능했다. 계획 거리는 최종 실행한 각 구간의 NavFn Dijkstra 경로 길이를 합산했다. 주행 거리는 약 30 Hz로 기록한 Gazebo 월드 좌표에서 이웃한 두 점 사이의 평면 거리를 합산했다. 가방이 없는 구간만 공차에 더했고, HOME 출발과 최종 복귀를 포함했다.

FIFO는 11,970개, 최적화는 8,095개의 샘플을 기록했다. 가장 긴 샘플 간격은 각각 0.036초와 0.036초였다. HOME 도착 시 월드 좌표 오차는 각각 0.040 m와 0.039 m였다.

첫 최적화 시도에서는 G1 인계 후 S4로 이동하던 중 위치 추정이 어긋나 Nav2가 중단됐다. LiDAR 관측과 지도 형상을 대조한 뒤 공항 SIM에 한해 AMCL의 센서 모델과 모의 바퀴 오차 설정을 조정했다. 새 프로필로 두 방식을 HOME에서 다시 시작했다. 부팅 직후 위치 추정 노드가 준비되지 않아 주행 전에 끝난 시도도 있었다. 위 표는 같은 설정에서 완료된 두 미션만 집계했다.

이 결과의 적용 범위는 이 지도와 다섯 주문이다. 공차 감소율의 반복 재현성, 승객·실제 가방을 포함한 하중의 영향, 웹에서 사람이 직접 인계하는 과정과 강의실 실차 주행은 별도 검증 대상이다.

### 저장된 원본으로 거리 다시 계산하기

빌드한 ROS2 워크스페이스의 `ros2_ws/install/setup.bash`를 적용하고 저장소 루트에서 실행한다. 두 명령으로 보관한 비용표, 약 30 Hz 궤적, D의 목표 송신·성공 기록에서 표의 수치를 다시 계산하고 대조한다.

```bash
evidence="$(mktemp -d)"
unzip -q experiments/airport_sim/results/measurement_inputs.zip -d "$evidence"
python3 experiments/airport_sim/report_runs.py "$evidence" > "$evidence/comparison.json"
diff -u experiments/airport_sim/results/comparison.json "$evidence/comparison.json"
```

2026-11-30에 위 절차로 재계산한 결과가 보관된 `comparison.json`과 일치했다. 공항 테스트 5건과 생성된 SDF 검사도 통과했다.

[구간별 거리와 목표 ID](legs.csv) · [검증 결과 JSON](comparison.json) · [실행 방법](../README.md) · [재계산용 계측 원본](measurement_inputs.zip)

## 가방 이탈 회차 원본으로 재검사하기

2026-12-09 ARM64 UTM의 공항 SIM에서 가방 이탈 후 복구와 HOME 복귀를 검증한 한 회차를 `slot_stop_inputs.zip`에 보관했다. 계산에 필요한 비용표, Gazebo 전체·정지 구간 좌표, D 로그, 미션 요약, 실행기가 저장한 검증 결과가 들어 있다. D 로그의 Waypoint 파일 경로에서 개인 작업 폴더 접두부만 제거했다. 저장소 루트에서 다음 명령으로 Gazebo를 다시 띄우지 않고 같은 결과를 확인할 수 있다.

```bash
evidence=$(mktemp -d)
unzip -q experiments/airport_sim/results/slot_stop_inputs.zip -d "$evidence"
PYTHONPATH=ros2_ws/src/route_optimizer python3 experiments/airport_sim/report_runs.py "$evidence" --policy slot-stop > "$evidence/replayed.json"
diff -u "$evidence/slot-stop.audit.json" "$evidence/replayed.json"
```

이 회차의 가상 이탈 입력 직전 표본부터 정지 관측 시작까지 이동 거리는 0.1743m(2.016초), 이후 2.016초 동안 시작점 대비 최대 변위는 0.000m였다. 모의 작업자 승인 뒤 G8 하역과 HOME 복귀를 완료했고 HOME 오차는 0.0339m였다.

## FollowPath 수락 지연과 실패 후 이동

2026-12-09, Ubuntu 24.04 ARM64 UTM·Jazzy Nav2 1.3.14. G1·S2로 각각 주행하던 기존 실패에서는 경로 계획 수락 후 별도 액션인 FollowPath의 수락 경고가 나왔다. 당시 하위 액션 양 끝의 시각은 기록하지 않아 자연 지연의 위치는 미확인이다.

공항 SIM에서 S1 주행 중 두 번째 FollowPath의 **서버 수락 응답 송신 직전**에만 지연을 주고 클라이언트 송신·서버 수신·서버 응답·클라이언트 수신을 기록했다. 20ms 설정에서 50ms 지연을 주면 서버가 응답을 썼지만 클라이언트 수신 없이 상위 주행이 실패했다. 공항 기본 트리의 FollowPath를 100ms로 조정한 뒤 같은 지연에서 왕복 50.83ms로 수락했고 가방 1개 상한으로 7목표·6인계·HOME 1회를 완료했다. 250ms 지연에서는 여전히 상위 목표 1회 송신 후 실패했다. 이 실패를 성공 집계에서 제외한다.

[원본 발췌](follow_ack_inputs.zip)의 각 폴더에 두 번째 요청의 단조 시계(나노초), 프로세스 ID, 시퀀스 번호, 사건명을 보관했다. `new250`은 하위 목표 자동 취소가 없는 실행기, `release250`은 다른 제어 클라이언트가 없는 격리 시험에서 상태로 관측한 하위 UUID에 취소를 보낸 **실험용 대조**다. 후자는 배포 구성에 포함하지 않았다. 독립 클라이언트도 같은 상태 토픽에 목표를 남길 수 있다. 운영 환경에서 자동 취소하려면 상위 주행과 하위 UUID의 소유 관계부터 증명해야 한다.

| 250ms 지연 후 측정 | 실패 로그 뒤 첫 표본부터 마지막 표본까지 최대 변위 | 표본 수 | 관측 길이(SIM 시각) | 마지막 2.088초의 최대 변위 |
|---|---:|---:|---:|---:|
| 기본 실행기 | 0.496m | 193 | 6.912초 | 0.163m |
| 하위 UUID 지정 취소 대조 | 0.037m | 285 | 10.224초 | 0.000m |

수치는 별도 관측기가 받은 Gazebo 월드 좌표로 계산했다. 최대 변위는 관측 구간의 첫 점에서 가장 먼 점까지의 직선거리다. 실패 시각은 Nav2 로그의 호스트 시각과 비교했고, 첫 표본은 각각 약 27ms 뒤에 받았다. 두 창의 길이가 달라 제동 성능의 개선율을 산출할 수 없다. 저장된 CSV로 재계산하려면 저장소 루트에서 다음을 실행한다.

```bash
python3 - <<'PY'
import csv, io, math, re
from decimal import Decimal
from zipfile import ZipFile

with ZipFile("experiments/airport_sim/results/follow_ack_inputs.zip") as z:
    for name in ("new250", "release250"):
        log = z.read(name + "/nav2.txt").decode()
        stamp = re.search(r"\[([0-9.]+)\].*\[bt_navigator\]: Goal failed", log)[1]
        failed_ns = int(Decimal(stamp) * 10**9)
        rows = csv.DictReader(io.StringIO(z.read(name + "/motion.csv").decode()))
        points = [(int(r["sim_ns"]), (float(r["x"]), float(r["y"])))
                  for r in rows if int(r["wall_ns"]) >= failed_ns]
        tail = [p for p in points if points[-1][0] - p[0] <= 2_100_000_000]
        def drift(window):
            return max(math.dist(point, window[0][1]) for _, point in window)
        print(name, len(points), f"{drift(points):.3f} m", f"{drift(tail):.3f} m")
PY
```

### 상위 목표 취소와 제어기 경로 갱신이 겹친 경우

2026-12-10 Jazzy 공항 SIM에서 단일 클라이언트가 HOME에서 S1으로 보낸 NavigateToPose 핸들을 직접 취소했다. 두 번째 FollowPath 수락 응답 송신을 늦추고, 지연 구간에 들어간 것을 확인한 직후 상위 핸들에 취소를 요청했다. 별도의 주문·재시도·인계 요청은 없었다. 두 회차 모두 취소 서비스 응답의 UUID가 송신한 UUID와 일치했고, 상위 액션 결과는 CANCELED였다.

| 하위 수락 응답에 주입한 지연 | 상위 결과 수신 뒤 독립 위치 표본 | 관측 구간 (SIM) | 첫 표본 기준 최대 변위 | 마지막 약 2초의 최대 변위 |
|---|---:|---:|---:|---:|
| 50ms | 167 | 5.976초 | 1.131m | 0.802m |
| 250ms | 167 | 5.976초 | 1.108m | 0.797m |

[원본](cancel_ack_inputs.zip)에 같은 회차의 액션 UUID·시각, 제어기 로그, 결과 수신 이후 Gazebo 월드 좌표를 보관했다. 두 경우 모두 한 번씩 측정했다. `result_observed_ns`는 클라이언트가 취소 응답과 최종 결과를 모두 확인한 호스트 단조 시각이며, 표의 관측 길이는 월드 좌표 메시지의 첫·마지막 SIM 시각 차이다. 첫 표본을 원점으로 각 표본까지의 직선거리 중 최댓값을 사용했다. 취소를 승인했다는 응답이나 상위 CANCELED만으로 차체 정지 또는 재출발 가능을 판정할 수 없다. 이 실험은 적재함 센서·사람의 재승인을 포함한 미션 회차와 별도다.

### 가방 이탈 후 정지와 제자리 회전 대조

`owned_stop_inputs.zip`에는 비용표, 관측 궤적, 정지 표본, 미션 결과와 D 로그의 송신·취소·종료·조회 행을 담았다. 세 회차 모두 S4와 G8에서 인계하고 HOME에 한 번 복귀했다.

| 회차 | 가방 이탈 뒤 관측 |
|---|---|
| repo01 | 하위 목표 종료와 위치 정지를 확인한 뒤 재승인. HOME 오차 0.034m |
| foreign01 | 별도 클라이언트의 하위 목표가 4초 뒤에도 실행 중. D는 UNKNOWN, 자체 송신은 2회. 해당 클라이언트가 취소한 후 재출발. 이탈부터 정지 관측 시작까지 이동 1.950m |
| rotation01 | 하위 목표 종료 직후 Gazebo의 독립 각속도 입력으로 5초간 회전. 마지막 2.16초 동안 위치 변화 0.0066m, 방향 변화 0.753rad(43.2도). D는 UNKNOWN이고 추가 송신 0회. 회전을 끝내고 정지 확인 뒤 재적재·승인·재출발. HOME 오차 0.035m |

독립 클라이언트의 관측은 해당 회차의 `control.txt`에 있다. 처음 두 회차의 궤적은 위치만 기록했다. rotation01의 정지 관측은 위치와 방향을 모두 기록했으며 57표본·2.016초 동안 최대 위치·방향 변화가 모두 0이었다. 1도 허용치는 이 SIM의 비교 조건이며 실차 기준은 미확정이다.

```bash
evidence="$(mktemp -d)"
unzip -q experiments/airport_sim/results/owned_stop_inputs.zip -d "$evidence"
for trial in repo01 foreign01 rotation01; do
  python3 experiments/airport_sim/report_runs.py "$evidence/$trial" --policy slot-stop
done
```

**Nav2 자체 실패 대조.** S4의 두 번째 FollowPath 수락 응답을 250ms 늦춘 격리 회차에서 상위 목표가 ABORTED가 됐다. 직후 복구 조회는 UNKNOWN, 별도 시도의 dispatch는 NOT_READY였으며 D 송신은 1회였다. 정지 근거를 얻은 뒤에만 NO_ACTIVE_GOAL로 바뀌었다. 이를 사용해 HOME까지 도착한 별도 회차에서 원래 S4 UUID를 다시 조회하자 UNKNOWN이었다.

또 다른 회차에서 별도 클라이언트가 `assisted_teleop`을 시작하고 조작 입력 없이 4초간 유지했다. 수정 전에는 아직 실행 중인데도 D가 NO_ACTIVE_GOAL을 반환했다. 수정 후에는 UNKNOWN이고 D 송신은 1회였다. 해당 클라이언트가 스스로 취소하고 2.16초의 SIM 시간이 지난 뒤 정지 근거를 확인했다. 이 시험은 D의 서비스 경계를 직접 검사했다.

원본 서비스 응답 요약과 송신 로그 발췌는 [controller_stop_checks.json](controller_stop_checks.json)에 있다.

### 실제 재출발에 사용한 정지 증거 재검사

`owned_release_inputs.zip`은 G8 재시도 직전에 D가 사용한 정지 근거와 별도 프로세스가 관측한 ROS 상태·월드 궤적을 함께 보존한다. 취소된 G8에서 실제로 송신한 하위 UUID 3개 모두 종료됐다. 재시도 판단에 사용한 63표본·2.232초 동안 위치·방향 변화는 0이었고, 독립 관측 자료에서도 같은 구간을 확인했다. 재출발부터 하역·HOME 복귀까지 완료했고 HOME 오차는 0.038m였다. 압축을 풀고 `python3 experiments/airport_sim/report_runs.py <압축을 푼 디렉터리> --policy slot-stop`을 실행하면 `stop_release`에서 대조 결과를 볼 수 있다.

### 회전·후진 수락이 늦게 도착한 경우

패키지의 실제 FollowPath가 S4에서 성공한 뒤 Spin 또는 BackUp을 실행하는 짧은 시험용 BT를 사용했다. 일반 공항 주행에서 돌발 장애물을 만날 빈도를 측정한 실험과 구분한다. 행동 서버 수락 응답을 4초 지연시켰을 때 기존 D는 상위 ABORTED 후 2.052초에 정지를 확인했다고 응답했다. 별도 관측자에게 회전 실행 상태가 보인 것은 3.888초 후였다. 그 회차에서 4.968초 시점의 방향은 최초 관측점보다 약 45도 돌아가 있었다. 추가 상위 목표는 보내지 않았다.

수정 후에는 송신 시점에 행동 종류와 UUID를 함께 남기고, 아직 상태가 보이지 않는 자기 행동이 있으면 재출발을 보류한다. 별도 관측자의 4초 지연 SIM에서 Spin과 BackUp 모두 CANCELED가 관측되기 전까지 보류됐다. 이때 두 SIM의 Nav2 lifecycle 재설정도 관측됐다. 3초 지연의 별도 Spin 회차에서는 취소가 3.060초, 최초 정지 확인이 5.328초였다. 자세·상태 전환과 발행 UUID는 controller_stop_checks.json의 delayed_behavior_ack에 있다. 이 시험은 재출발 승인 경계에 관한 것이며, 취소가 처리될 때까지 차체가 움직일 수 있다.

## 모바일 인계 화면에서 가방 재적재 후 출발

2026-12-13에 A #33 (`24a9ed8`)과 E #37 (`228091c`)을 함께 실행했다. ROS 2 Jazzy·Gazebo Harmonic 공항에서 실제 Nav2 목표를 사용했다. 휴대폰 조작은 Chromium 780×360 터치 에뮬레이션, 적재 상태는 ROS 센서 토픽으로 재현했다. 실제 휴대폰과 실차는 시험 범위 밖이다.

G8로 가는 도중 1번 칸의 가방을 2번 칸에 넣자 재출발 버튼은 잠긴 채였다. 1번 칸에 돌려놓은 뒤에도 원래 시도 ID가 유지됐다. 현장 화면에서 **재적재 확인 및 출발**을 한 번 누르자 HTTP 200 한 건이 기록됐고 새 Nav2 목표로 같은 G8에 도착했다. S4 적재와 G8 하역 인계는 각각 한 건이며 HOME 복귀 후 미션은 `completed`였다. [상태 표본·Nav2 기록·웹 요청·버튼 화면](mobile_resume_inputs.zip)

**재현 순서**

1. [공항 웹 SIM 실행 절차](../../../ros2_ws/src/mission_manager/WEB_SIM.md#가방-이탈-후-재출발-승인--sim-전용)에 따라 Gazebo, C·D, 정지 기능을 켠 A, `RUN_MODE=SIM`인 E를 새 DB로 시작한다.
2. 한 발행자에서 `/bag_slots`에 `[0,0]`을 20 Hz로 보낸다. 관제에서 S4 → G8을 등록하고 계획 적용 후 출발을 누른다.
3. 터치 브라우저에서 `/handoff`를 연다. S4 도착 후 센서를 `[1,0]`으로 바꾸고 1번 칸 적재를 확인한다.
4. G8 주행 중 `[0,0]`으로 바꿔 이탈을 확인한 뒤 `[0,1]`을 유지한다. 재출발 버튼이 잠기는지 확인한다.
5. `[1,0]` 상태에서 버튼이 켜질 때까지 기다린다. **재적재 확인 및 출발**을 한 번 누르고 같은 미션·목적지에 새 시도 ID가 발급되는지 확인한다.
6. G8 도착 후 `[0,0]`으로 바꾸고 하역을 확인한다. HOME 도착 후 재출발 요청 한 건, 수락된 인계 두 건, G8의 취소·성공 목표 UUID를 대조한다.
