# S1 주행 중 경로 요청 응답 시간 초과

공항 SIM의 한 주행 목표 안에서 Nav2는 경로를 여러 차례 계산한다. 2026-12-09 최초 실패 회차에서 D는 S1 UUID를 한 번 송신했고 FollowPath가 시작됐다. 외부 주행 목표 수락 약 1.25초 뒤 BT가 내부 ComputePathToPose 요청의 수락 응답 시간 초과를 기록했다. 같은 시각에 제어 주기 경고와 오래된 스캔 경고가 있었지만 당시 요청 송수신 시각은 없다. Gazebo 궤적에 남은 마지막 1.476초 동안 좌표 표본 간격은 최대 0.036초였다. 이 좌표만으로 BT 실행 스레드의 스케줄링이나 DDS 전달 시간을 알 수 없다.

### 구간별 대조

Jazzy Nav2 1.3.14, 4 vCPU ARM64 UTM. 100ms는 이 SIM 트리의 계획 액션 수락 대기 설정이다. Nav2는 ROS 시각으로 경과 시간을 계산하고, 각 tick에서 남은 시간 내에 전용 executor를 돌린다. 따라서 호스트에서 측정한 왕복 시간과 BT가 사용한 시간은 각각 구분해서 읽어야 한다.

| S1의 두 번째 경로 요청 | 요청 송신 → 플래너가 읽음 | 요청 송신 → 응답 송신 시도 | 요청 송신 → BT 클라이언트가 읽음 | 관측 결과 |
|---|---:|---:|---:|---|
| 새 비용표 156방향 생성 후 시작, 지연 주입 없음 | 0.286ms | 0.302ms | 0.686ms | S1 통과, 인계 6회, HOME 1회. 함께 기동한 다른 SIM은 준비 단계에서 실패 |
| 플래너의 응답 송신을 250ms 늦춘 이전 대조 | 0.150ms | 250.289ms | 기록 없음 | S1 1회 송신, ABORTED |
| 두 번째 요청을 보낸 BT 스레드의 시간 확인만 200ms 늦춤 | 0.073ms | 0.087ms | 기록 없음 | 응답 송신 함수는 0.116ms에 성공 반환. 다음 ROS 시각 확인까지 201ms가 지나 같은 경고, S1 1회 송신, ABORTED |

별도의 지연 주입 없는 부하 회차에서 S1 주행 중 네 번째 내부 경로 요청은 **83.043ms**가 걸렸다. 요청 송신 호출 시작부터 플래너가 읽기까지 82.803ms, 서버가 읽고 응답 송신을 호출하기까지 0.027ms, 응답 송신 시작부터 BT가 읽기까지 0.213ms였다. 두 시험 SIM 외에 다른 Gazebo 회차도 일부 겹쳤다. 이 요청은 성공했고 해당 미션은 HOME까지 완료했다. 이 측정은 지연 구간을 보여 주지만 DDS 전달과 OS 스케줄링이 각각 차지한 시간은 구분하지 못한다. 실제 launch 로그에서 추출한 [요청 1건의 기록](s1_ack_sample.txt)은 아래 CSV 도구로 다시 계산할 수 있다.

다른 Gazebo 회차를 모두 끝낸 뒤 같은 비용표로 두 SIM만 1초 간격으로 기동했다. 두 로봇 모두 첫 S1에 도착해 인계를 수락했다. 출발부터 첫 S1 도착까지 내부 계획 수락 응답은 각각 31/31건이었고, 최대 왕복은 각각 2.389ms와 2.765ms였다. 이 대조는 첫 S1 인계까지만 평가했다.

위 표의 마지막 두 지연은 원인을 분리하기 위한 실험 입력이다. 최초 자연 실패의 근본 원인은 미확인이다. 송신 함수의 성공 반환은 서버 측 관측이며, 수신 기록이 없으면 클라이언트가 응답을 읽었다고 판단할 수 없다.

### 다음 회차에 수락 응답 시각을 남기는 방법

저장소 루트에서 Jazzy와 프로젝트 워크스페이스를 source한 뒤 실행한다. 진단은 Linux·Jazzy·Fast DDS의 별도 프로세스 구성에서 확인했다. 로컬 SIM에서 사용할 때만 빌드한다. ROS 패키지 빌드에서는 이 디렉터리를 건너뛴다.

```bash
probe_build=$(mktemp -d)
cmake -S experiments/airport_sim/diagnostics/planner_ack -B "$probe_build"
cmake --build "$probe_build"
export ROS_DOMAIN_ID=102 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export GZ_PARTITION="moveit_planner_trace_${ROS_DOMAIN_ID}"
run_dir=$(mktemp -d)
unzip -p experiments/airport_sim/results/measurement_inputs.zip cost_snapshot.json > "$run_dir/cost_snapshot.json"
python3 experiments/airport_sim/run_case.py one-bag "$run_dir" \
    --trace-planner-acks "$probe_build/libplan_ack_probe.so"
python3 experiments/airport_sim/plan_ack_trace.py "$run_dir/one-bag.launch.log" > "$run_dir/plan-acks.csv"
```

두 SIM을 함께 측정할 때는 각 실행기의 도메인·파티션·결과 폴더를 다르게 설정한다. 미션이 중단된 경우에도 마지막 명령으로 실패 직전 요청을 확인할 수 있다. 선택한 경우에만 bt_navigator와 planner_server에서 경로 액션의 송수신을 기록한다. 관측 자체의 실행 비용이 있으며, 이 도구에는 지연 주입 기능이 없다.

- `goal`은 내부 계획 요청 UUID다. D가 보낸 S1 주행 UUID와 별개다. 각 요청의 송신·서버 수신은 이 UUID로 짝지으며, 각 프로세스 안에서는 DDS 식별자와 시퀀스 번호를 사용한다. 독립 비용 계산 클라이언트의 요청은 표에서 제외한다.
- `request_write_ms`는 클라이언트의 송신 함수 호출 자체에 걸린 시간이다. 기존 83ms 발췌에는 이 함수의 반환 지점이 없어 빈 칸으로 남는다. `request_to_server_ms`는 요청 송신 호출 시작부터 서버가 요청을 읽기까지, `server_processing_ms`는 거기서 수락 응답 송신 호출 시작까지다. 실제 경로 계산 완료 시각은 포함하지 않는다.
- `reply_write_ms`는 서버 측 응답 송신 호출에 소요된 시간이다. `reply_rc=0`이면 그 함수가 성공했다. `reply_to_client_ms`는 응답 송신 호출 시작부터 클라이언트가 읽기까지이며, `reply_write_ms`와 일부 겹칠 수 있다. `round_trip_ms`는 두 프로세스에서 기록한 호스트 단조 시계 기준 왕복이다.
- 빈 칸은 해당 경계에서 기록을 확보하지 못했다는 뜻이다. 해당 회차의 Nav2 경고와 D 목표 로그를 함께 확인한다.

### FollowPath 제어 요청의 송신자를 대조하는 방법

같은 라이브러리로 실행할 때 `--trace-follow-acks "$probe_build/libplan_ack_probe.so"`를 선택하면 bt_navigator와 controller_server의 FollowPath 수락만 기록한다. 회차가 중단돼도 아래 명령으로 클라이언트가 실제로 보낸 목표와 수신 여부를 확인할 수 있다.

```bash
python3 experiments/airport_sim/plan_ack_trace.py "$run_dir/one-bag.launch.log" --follow
python3 experiments/airport_sim/plan_ack_trace.py experiments/airport_sim/diagnostics/planner_ack/follow_shared_client_sample.txt --follow
```

2026-12-10 공항 SIM에서 S1 주행 중 별도 클라이언트가 같은 전역 계획 토픽의 459개 자세로 FollowPath를 요청했다. 제어기는 두 요청을 모두 받았다. [원본 발췌](follow_shared_client_sample.txt)에서 시퀀스 번호는 모두 1이다. BT가 보낸 목표는 `5f446763…` 한 건이고 왕복은 1.772ms였다. 별도 클라이언트가 수락받은 `2996403f…`는 서버 기록에만 있어 CSV에서 제외된다. 이 회차에서 D가 S1에 보낸 주행 목표 한 건은 ABORTED였다.

또 다른 회차에서는 S1 주행 중 같은 bt_navigator가 하위 목표를 두 번 보냈고 각 UUID는 달랐다. 두 번째 응답을 250ms 지연시키자 제어기의 응답 송신 함수가 반환됐지만 BT의 응답 수신 기록이 없었고 상위 목표가 실패했다. 이 도구는 송신·수신 경계를 관측한다. 상위 미션 UUID를 하위 요청에 담지 않으므로 같은 프로세스가 처리하는 여러 미션의 소유 관계나 차체 정지는 별도로 확인해야 한다.
