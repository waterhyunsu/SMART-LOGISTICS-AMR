# R3 · 동적 장면 사전 등록

공항 직선 4 m를 원점으로 옮긴 2D 차동구동 모형에서 Jazzy의 실제 플러그인을 매번 새 프로세스로 로드한다. Gazebo·센서·미션 서버와 분리한다. 정답 물체 위치로 6 m 창, 5 cm 격자, 반경 0.22 m, 팽창 0.70 m, 감쇠 계수 3의 비용 지도를 매 0.05초 주입한다. 벽이 없는 국소 시험장이며 좁은 통로만 양쪽 경계를 만든다. 제어기별 내부 파라미터는 기존 profiles.yaml을 유지한다. 공통 모형에서 선속도 −0.35~0.5 m/s, 각속도 ±1.9 rad/s, 가속도 2.5 m/s², 3.2 rad/s²로 제한한다. 속도 입력은 표준 출력 파이프를 통해서만 받는다. ROS 주행 토픽을 발행하지 않는다.

- 시드 301~310에 따른 동일한 물체 배치와 출현 시점, 제어기 순환. 300은 개발용으로 제외한다. MPPI의 내부 난수와 플러그인 내부 ROS 시계는 고정되지 않는다. 20 Hz는 모형 시간이다.
- S1 일반, S2 고정 원형 가방, S3 횡단, S4 저속 선행, S5 두 횡단과 한 선행, S6 좁은 통로, S7 전폭 차단. 정확한 반경·속도·식은 study.py의 scene을 따른다. 연구용 원형 대역이며 사람 인식 시험이 아니다.
- 제어기가 유효한 명령을 내지 못하면 0 명령을 적용한다. 표면 간격 12 cm 이하에서 공통 정지 명령을 잠그고 감속 이후에도 2초 동안 접촉 여부를 본다. 6초 연속 정지 또는 25초에서 종료. S7은 차단 앞 정지를 별도로 평가한다. 15 cm 미만은 근접 경고로 별도 집계한다. 이 문턱은 실차 안전 기준으로 승인되지 않았다.
- 비교 후보는 접촉·보호정지와 근접 노출, 진행 가능성, 선·각 jerk, 소요 시간과 연산 여유 순으로 검토한다. 플러그인 단독과 융합 연구 후보를 구분하고, 센서와 독립 정지·복구를 확인하기 전에는 운영 제어기를 확정하지 않는다. 원본, 실패와 시간 초과를 모두 남긴다.

## 재현과 보존

Ubuntu 24.04 ARM64 UTM, ROS 2 Jazzy Nav2 1.3.14, Python 3.12, NumPy·SciPy·PyYAML. 저장소 루트에서 시작한다. 기존 폴더에 덮어쓰지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
cd experiments/controller/dynamic
export ROS_DOMAIN_ID=101 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
cmake -S . -B /tmp/r3-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/r3-build
python3 -m pytest -q
python3 study.py /tmp/r3-a
python3 analysis.py /tmp/r3-a DWB MPPI RPP
python3 study.py /tmp/r3-b --predict --scenes 3 5
python3 analysis.py /tmp/r3-b DWB MPPI RPP --scenes 3 5
# 저장된 원본만으로 지표를 재계산하려면
python3 analysis.py data/plugins DWB MPPI RPP
python3 analysis.py data/yield DWB MPPI RPP --scenes 3 5
```

모든 실행은 Git HEAD가 바뀌지 않은 깨끗한 전용 체크아웃에서 수행한다. 원본의 sha는 실행 중 HEAD이며 summary.csv에도 포함된다. 압축 JSONL 한 줄에 한 회차를 담는다. samples 열은 순서대로 모형 시각(s), x, y, yaw, 모형 v·ω, 정지 명령 반영 후 v·ω, 플러그인 계산 ms, 추가 계산 ms, 누적 최대 RSS(KiB), 프로세스 CPU 누적 초, 원 사이 최소 간격(m), 등속 직선 TTC(s), 상태(1 도착, 0 명령, −1 유효 명령 없음), 대기, 보호 정지 잠금, 원래 명령 v·ω다. 무한대는 null이다. 속도 단위는 m/s, rad/s다.

시간 초과 등 실패를 빼지 않는다. S7 정지는 6초 연속 정지 후 간격 12 cm 초과를 별도 조건으로 둔다. 선·각 jerk는 모형 속도와 적용 명령을 각각 20 Hz 등간격에서 Savitzky–Golay 3차·7점 2차 미분해 RMS로 계산하고 5·9점 민감도도 남긴다. 명령 발생 시점부터 목표 판정까지 측정하므로 정차 완료 뒤의 진동은 포함하지 않는다. 급변은 선 2 m/s², 각 2.5 rad/s² 초과 진입, 진동 대용치는 각속력 0.1 rad/s 초과 표본의 부호 변경이다. 추종 RMSE는 원래 직선 기준이다. 우회 시 의도한 편위도 포함한다.

플러그인 계산은 setPlan(경로 변경 시), 목표 판정과 computeVelocityCommands를 포함한다. 시간은 단조 시계로 측정한다. 모형 적분, 격자 생성, 파이프 통신과 ROS 네트워크는 포함하지 않는다. 50 ms 초과는 이 계산의 예산 초과이며 실제 ROS 주기 위반률과 다르다. CPU는 첫~마지막 표본의 프로세스 사용 시간 차이고 메모리는 최대 RSS다. H3 실차 판정은 유보한다.

## 1차 판정 (2026-12-08)

정답 물체 좌표를 20 Hz로 받는 가속 모형이다. 접촉은 두 원이 표본에서 겹친 회차이고 사람이나 실차 충돌을 의미하지 않는다. [기본 210회](data/plugins/summary.csv) · [횡단 대기만 추가한 60회](data/yield/summary.csv).

| 결과 (각 10회) | DWB | MPPI | RPP |
|---|---:|---:|---:|
| S1 일반 도착 | 10 | 10 | 10 |
| S2 가방 우회 도착 | 0 | 0 | 0 |
| S3 횡단 도착 / 접촉 | 0 / 7 | 0 / 7 | 0 / 7 |
| S4 선행 도착 | 10 | 7 | 10 |
| S5 혼잡 도착 / 접촉 | 0 / 7 | 2 / 6 | 0 / 7 |
| S6 좁은 통로 도착 | 10 | 10 | 10 |
| S7 차단 앞 정지 | 0 | 10 | 10 |
| 기본 계산 P99(ms) / 50 ms 초과 횟수 | 4.425 / 2 | 5.297 / 1 | 0.168 / 0 |
| S3·S5 대기 추가 도착 / 접촉 (20회) | 20 / 0 | 20 / 0 | 20 / 0 |

기본 210회 중 횡단·혼잡은 도착 2/60, 접촉 41/60이다. 혼잡 시험의 처음 횡단은 S3와 같은 궤적이다. 각각 독립인 60개 다른 보행 상황으로 일반화할 수 없다. 정지한 로봇도 횡단선에 남으면 계속 걷는 모형과 겹친다. [대기 규칙](crossing.py)은 경로 앞 1.65 m 안의 횡단자가 향후 3.5초 안에 중앙선 주변을 점유하면 정지 명령을 준다. 물체의 현재 위치와 속도를 정확히 안다는 가정이다. 대기 추가 시 전체 최소 간격 0.240 m. 이 효과는 FOT와 분리한다.

**연구 대조군은 RPP + 횡단 대기**로 둔다. 선행·좁은 통로·차단 정지에서 각각 10/10, 기본 연산 예산 초과 0회이며, 대기 후 횡단 구간의 최저 간격은 0.240 m다. S2에서는 10/10 정지하고 통과하지 못해 앞단 궤적 생성의 효과를 비교하기 좋다. 제어기 단독은 모두 접촉이 있어 운영 선정에서 탈락한다. 비교용 태그는 실차 승인이나 P-011 확정이 아니다. 가중치 평가로 안전 미달을 상쇄하지 않는다.

보행자 추정, 관측 유실과 노이즈, 제동 한계, 통로 차단 후 전역 재계획은 별도 단계다. 공통 시뮬레이션 정지 모델은 실제 안전 계층을 대신할 수 없다.

## 2~3단계 · 저속 Frenet 참조 경로

[Werling 외, ICRA 2010](https://doi.org/10.1109/ROBOT.2010.5509799)의 기준선 방향 진행량 s와 횡방향 편차 d를 분리하는 방식과 [PythonRobotics 저속 구현](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py#L202-L237)을 참고했다. 차량용 종단 조건과 조향 모델을 그대로 이식하지 않았다. [오프라인 계산](../frenet.py)과 [연결 코드](hybrid.py)를 분리했다.

4 m 직선의 s(t)와 좌우로 나갔다 돌아오는 d(s)에 5차 다항식을 썼다. 0~1로 정규화한 u에 대해 10u³−15u⁴+6u⁵를 사용해 각 끝에서 1·2차 미분이 0이다. 횡편위 ±0.8, ±1.0, ±1.2 m와 시간 15, 17, 19, 21초를 탐색한다. 20 Hz 표본에서 속도·가속도, 지도 경계, 고정 물체와의 간격(0.32 m + 반 주기 이동 여유 0.0125 m)을 검사한다. 길게 돌아가는 해를 억제하는 시간·편위 제곱·미분 비용은 실험용 가중치다. 같은 편위에서는 더 긴 시간이 점수를 높여 첫 유효 후보에서 멈춘다.

실험 실행기를 선택했을 때만 출발 시점에 한 번 생성한다. 선택된 경로의 위치·방향만 FollowPath에 넘기고 속도는 RPP가 정한다. 후보의 소요 시간, 간격과 저크가 실행 중 보장되지는 않는다. 주기적으로 궤적을 갱신하거나 시간표까지 추종하는 완전한 FOT는 구현하지 않았다. 후보가 없으면 모형에서 정지 명령을 유지한다. Gazebo 우회 실행기는 목표 전송 전에 종료한다. 이미 이동 중인 로봇의 정지를 보장하는 장치는 아니다.

## 4~5단계 · 효과 분리와 Gazebo 교차 확인

[대조군](data/control/summary.csv)과 [실험군](data/hybrid/summary.csv)은 같은 횡단 대기 규칙을 사용했다. 비교 기준 태그는 r3-baseline-sim-v1(4f02a24)이다. 두 조건은 동일 실행 버전 1d2b834에서 다시 측정했다.

| 2D 모형 | RPP + 대기 | RPP + 대기 + Frenet |
|---|---:|---:|
| S1~6 도착 | 50/60 | 60/60 |
| S2만 도착 | 0/10 | 10/10 |
| S3·5 도착 | 20/20 | 20/20 |
| S7 정지 충족 | 10/10 | 10/10 |
| 모든 장면 겹침 | 0/70 | 0/70 |
| 계산 P99 / 최대(ms) | 0.179 / 1.658 | 0.216 / 67.061 |
| 50 ms 초과 | 0 | 1 |

도착 증가는 S2에만 있었다. 우회한 S2의 평균 주행 시간 9.255초, 평균 이동 거리 4.219 m, 회차별 최소 간격의 평균 0.398 m. 기본형은 정지로 종료돼 완료 시간과 승차감 우열을 비교할 수 없다. S6 시드 306의 4.5초에서 플러그인 쪽 약 67.06 ms가 관측됐다. 이때 새 후보 생성은 없었다. 원인과 실시간성은 미확인이다.

[Gazebo 원본](data/gazebo)은 공항 월드 사본의 직선 x=5.6→9.6 m에서 AMCL, 레이저, Nav2 제어기 및 기존 충돌 감시를 사용했다. 지도에 없는 원통을 배치했고 제어기만 보려고 전역 재계획 없이 FollowPath를 호출했다. S2 우회기에만 사전 좌표를 제공했다. S3은 실제로 원통을 옮겼고 예측 대기는 연결하지 않았다. 이 시험은 보행자 인식 성능을 측정하지 않는다.

| 장면 | 기본 DWB | 기본 MPPI | 기본 RPP | Frenet + RPP |
|---|---|---|---|---|
| S2 시드 301 | 중단 105 | 중단 105 | 중단 104 | 도착 10.04초 |
| S2 시드 305 / 310 | 미측정 | 미측정 | 모두 중단 104 | 도착 10.44 / 10.48초 |
| S3 시드 301 액션 / 최소 간격 | 도착 / −14.1 cm | 도착 / −1.3 cm | 중단 104 / −5.3 cm | 미측정 |

S2 우회 세 회차의 최소 간격은 각각 36.6, 37.9, 50.4 cm다. S3는 각 1회 탐색으로, 액션 종료 후 약 0.5초까지 기록했다. 위치 서비스로 옮긴 원통은 사람의 물리 반응을 모사하지 않는다. 월드 오도메트리와 최근 물체 위치를 짝지어 중심 거리에서 반경을 뺐다. 시각 차이와 원형 근사 오차가 있어 음수는 안전 검토 신호로만 쓴다. 접촉 센서 판정이 아니다. 위치 변경 요청이 실패한 초기 시도 두 건은 제외했다. 별도 프로세스에서 요청한 뒤 위치 변화도 확인했다. JSON의 sha는 저장 시점 HEAD다. 첫 FOT 301 실행 중 1d2b834에서 56eb9d8로 바뀌었고 해당 변경은 횡단 준비와 자료 저장이다.

## 6단계 · 통합 판단

기존 기본 설정의 [가방 이탈 회귀](data/slot-stop.json)는 S4 적재, G8 이동 중 취소, 정지 관측 구간 최대 변위 0 m, 수동 재승인, G8 하역, HOME 복귀를 통과했다. 인계 2회, HOME 오차 약 3.2 cm다. 이 시험에 Frenet을 켜지 않았다. 실험 경로 생성기는 cmd_vel 발행자를 추가하지 않는다. 실제 제어 전환, 센서 지연·소실, 후보 소진 중 제동 및 전역 경로 재요청, 취소 중 우회 중단, 다중 주문과 결합한 전체 미션은 미검증이다. D와 독립 정지 및 경로 갱신 조건을 확인할 때까지 MPPI 기본값을 유지한다. 실차 시험과 main 병합은 보류한다.

### 추가 재현 명령

저장소 루트에서 위의 빌드와 별도로 ROS 워크스페이스를 빌드한 뒤 실행한다. 출력 경로는 실행마다 새로 잡는다. Gazebo는 한 번에 하나씩 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=103 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
export GZ_PARTITION=r3_isolated_103_$$
out=$(mktemp -d)
unzip -p experiments/airport_sim/results/measurement_inputs.zip cost_snapshot.json > "$out/cost_snapshot.json"
python3 experiments/airport_sim/run_case.py slot-stop "$out"
cd experiments/controller/dynamic
python3 study.py "$out/control" --profiles RPP --predict
python3 hybrid.py "$out/hybrid"
for mode in control hybrid; do python3 analysis.py "$out/$mode" RPP; done
for seed in 301 305 310; do
  python3 gazebo.py RPP 2 "$out/RPP2_$seed" --seed "$seed"
  python3 gazebo_hybrid.py "$out/FOT2_$seed" --seed "$seed"
done
for p in DWB MPPI; do python3 gazebo.py "$p" 2 "$out/${p}2"; done
for p in DWB MPPI RPP; do python3 gazebo.py "$p" 3 "$out/${p}3"; done
# 저장된 결과 시각화 (Matplotlib, Pillow, Noto CJK)
python3 figures.py
```

### 추가 반례 S8 · 출발하고 2초 뒤에 생긴 가방

S2와 같은 좌표에 t=2초부터 정지 가방을 넣었다. 이 50회는 최초 410회 이후 반례 확인용으로 분리했다. [세 기본형 각 10회](data/r3-s8/summary.csv)와 [출발 전 계산만 하는 실험군 10회](data/r3-s8-h/summary.csv)는 모두 도착 0회, 겹침 0회다. DWB 9회, MPPI 1회는 시간 초과였다. 주행 중 가방을 새로 발견해도 기존 실험군은 이미 최초 계산을 마친 상태다.

[정지 후 1회 갱신](replan.py)은 직선에서 관측한 정지 물체 한 개가 감속 중 같은 위치에 남고 로봇이 정지했을 때만 적용한다. 관측 소실·변경, 후보 부재 시 계속 정지한다. 옆으로 가장 멀리 나가는 점을 남은 가방 거리의 80%에 두고 작은 편위부터 0.8~1.4 m, 가상 지속 시간 15~45초를 탐색한다. 가속도 한계에 맞는 후보를 찾기 위해 긴 시간도 허용했다. 이 시간은 기하 경로의 가능성 검사에만 쓰며 25초 시험 제한이나 RPP의 속도 명령에 적용하지 않는다.

[결과](data/replan/summary.csv)는 도착 5/10, 나머지 5회는 새 후보 없이 정지, 겹침 0회다. 후보 검사 간격은 34 cm 이상이지만 실행한 모형의 최소 간격은 23.4 cm까지 줄었다. 추종 오차를 포함한 여유 검증 없이는 채택할 수 없다. 같은 시드로 설계를 검토했으므로 독립 검증 세트가 아니다. Gazebo와 실차에서 이 갱신기는 사용하지 않았다.

```bash
python3 study.py "$out/s8" --scenes 8
python3 hybrid.py "$out/s8-first" --scenes 8
python3 replan.py "$out/s8-update"
python3 analysis.py "$out/s8" RPP MPPI DWB --scenes 8
for mode in s8-first s8-update; do python3 analysis.py "$out/$mode" RPP --scenes 8; done
```

[주행 속도·가속도·저크](figures/05-motion.png) · [궤적과 계산 시간](figures/06-controllers.png) · [도착률](figures/07-surprise.png) · [Gazebo 로그 재생](figures/04-gazebo.gif)

## 현재 자세 기반 공항 Gazebo 후속 비교

[실험 절차](ROLLING.md) · [144회 분석과 궤적](data/rolling/README.md)
