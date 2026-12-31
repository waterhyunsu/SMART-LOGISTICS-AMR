# F75 도착 후 센서 재시작과 HOME 전 Nav2 재생성 [합성 환경 확인 · 실차 미확인]

기준 main `692bdd3`. 실제 Jazzy Nav2 1.3.13·AMCL, A의 `onboard_nav.py`와 두 플러그인을 사용했다.
기체·라이다·오도메트리·계산 개시 통지는 `robot.py`가 대신하고 지도는 `world.py`의 합성 방이다.
실차, #69 구동기, `run_one`, 실측 지도는 포함하지 않는다. 플러그인은 잠금 사유 로그만 추가한 사본을 썼다.

## 확인된 절차

1. F75 도착·정지를 확인하고 구간 실행기를 끝낸다. 이때 AMCL 위치를 F75 확정 위치로 보관한다.
2. `/lifecycle_manager_navigation/manage_nodes`에 `RESET`(3), 이어서 `CONFIGURE`(5)를 보내고 각각 `success`를 확인한다. `lifecycle_manager_localization`은 건드리지 않는다.
3. `/map`, `/amcl_pose` 발행자가 그대로인지 확인하고, 나머지 발행자 ID를 다시 읽는다. 최초 HOME은 다시 계산하지 않는다.
4. HOME 구간의 센서·오도메트리를 시작한다.
5. 정지 상태에서 1의 F75 위치를 AMCL에 한 번 지정하고 새 위치 표본으로 대조한다.
6. `RESUME`(2)로 활성화하고 `/moveit/observed_occupancy` 수신을 확인한다.
7. HOME은 별도 요청과 승인으로 보낸다.

## 발행자 변경

| 발행자 | RESET → CONFIGURE 후 |
|---|---|
| `/map`, `/amcl_pose` | 유지 |
| `/cmd_vel`(collision_monitor), `/cmd_vel_nav`, `/cmd_vel_smoothed` | **변경** |
| `/navigate_to_pose/_action/status`(목표 상태) | **변경** |
| `/plan`, `/compute_path_to_pose/_action/status`, `/moveit/observed_occupancy`, `/follow_path/_action/status` | **변경** |

`run_one`은 HOME 저장 때의 ID와 하나라도 다르면 구간을 거부한다. 재생성 뒤 3의 ID로 다시 묶는 단계가 필요하다.
그때도 `/map`, `/amcl_pose`, 최초 HOME·F75 쌍은 처음 값과 같아야 한다.

## 방식 비교 (12/31, 최종 설정)

| 방식 | HOME 결과 |
|---|---|
| 재생성 없음 | 실패. 격자 0Hz, LockedRPP 잠금 유지, 이전 목표가 남아 상태 2행 |
| PAUSE → RESUME | 실패. 위와 같음. 비활성화로는 이전 발행자 정보가 지워지지 않음 |
| 제어기·플래너만 직접 전환 | 도착했으나 부적합. lifecycle manager가 `controller_server IS DOWN`으로 판단해 전체를 내렸다가 다시 올림 |
| RESET → CONFIGURE → RESUME을 센서 시작 전에 실행 | 실패. 활성화 응답 없음(40초) |
| 위 절차에서 AMCL 재지정 생략 | 실패. 실제 HOME에서 118cm 벗어남 |
| **위 절차 전체** | **5/5 성공** (단독 1회, 두 세트 동시 실행 4회) |

새 오도메트리는 (0,0,0)에서 시작한다. 유지한 AMCL은 이를 이동으로 해석해 재지정 전 34~50cm, 176~179도 틀렸고, 재지정 후 2.3~4.4cm, 0.6도 이내였다.

최종 5회 실제 위치 오차는 F75 2.9~4.7cm, HOME 6.8~9.8cm(3회가 8cm 초과), 방향은 모두 4.6도 이하였다. HOME은 F75 시점 위치 오차까지 더해진다. A의 도착 판정은 AMCL 위치를 쓰므로 실제 오차는 바닥 기준으로 따로 잰다.

## 같은 시험에서 찾은 주행 중단 원인

| 원인 | 현상 | 수정 |
|---|---|---|
| progress_checker 8cm·0.5rad / 10초 | 0.01m/s 접근에서 0.1rad/s 회전으로 바뀔 때 정체로 판정, LockedRPP 잠금. 기존 설정 F75 구간 8회 중 5회 잠김 | 4cm·0.25rad |
| 1Hz 재계획이 위치 도달 기록을 지움 | AMCL이 5cm를 넘나들면 거의 다 돈 뒤 반대로 회전. 단독 3회 F75 회전 3.64·5.22(95초 초과)·4.82rad | 경로가 막힐 때만 재계획하는 Nav2 기본 트리. 최종 5회 3.07~3.17rad |
| 기본 트리의 복구 동작 | LockedRPP가 잠긴 뒤에도 `behavior_server`의 Spin이 기체를 돌림 | 위 트리에는 복구 동작이 없음. 실패하면 목표 종료 |
| `default_server_timeout` 20ms | CPU 과부하 때 서버 수락을 놓쳐 목표 중단 | 100ms |

중간에 세 세트를 동시에 돌린 구간(10:50~11:03)은 CPU 과부하로 결과를 비교에서 제외했고, 네 번째 원인을 찾는 데만 사용했다.

## 실행

`robot.py`, `world.py`와 같은 폴더에서 실행한다. 플러그인을 빌드한 환경과 격리된 `ROS_DOMAIN_ID`, LOCALHOST가 필요하다. 왕복 한 번에 약 3분 30초 걸린다.
```bash
python3 run.py full /tmp/leg_rebuild /절대경로/nav2_real.yaml   # none, pause, two, full_early / --no-seed
```

## 남은 확인

- [미확인] 실차, 기체 보드 부하, 실측 지도와 실제 라이다. #69·`run_one`과 결합한 재연결.
- [미확인] HOME 저장 전부터 내비게이션이 ACTIVE이면 ObservedObstacles가 정지 세션의 라이다에 고정돼 첫 F75도 막힐 수 있다(코드 판단). HOME 저장 때는 CONFIGURE까지만 하고 F75 센서 시작 뒤 활성화하는 순서를 A와 확인한다.
- [팀합의필요] 재계획 방식 변경 뒤에도 A의 경로·거리 감시가 그대로 맞는지 A가 확인한다.
