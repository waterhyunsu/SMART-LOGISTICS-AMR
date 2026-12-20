# 강의실 단일 목적지 이동 · A 로컬 MOCK

> 물류 미션과 양방향 점유를 검증할 때는 [A-1 통합 MOCK](../../../experiments/classroom_prep/operator/A1_MOCK.md)을 실행한다. 아래 단독 서버는 같은 포트를 사용하므로 먼저 종료한다.

[이동 API 계약](../../../docs/REAL_NAVIGATION_API.md) · [OpenAPI](../../../docs/real_navigation.openapi.yaml) · [기존 예제 13건](../../../experiments/classroom_prep/operator/examples.json)

E의 FastAPI에서 A의 HTTP 응답을 시험하는 서버다. 같은 Ubuntu 환경에서 `http://127.0.0.1:18766`을 사용한다. 브라우저는 E에 연결한다.

지도, 좌표, 현장 승인, C·D 준비 상태, 물류 점유 및 주행 이벤트는 모두 합성값이다. 서버는 ROS·Nav2·실차에 연결하지 않는다. 실제 물류 미션과의 상호 배제, 기체 정지, 현장 도착 정밀도는 이 시험으로 판정할 수 없다.

## 실행과 조회

터미널 1에서 저장소 루트 기준으로 실행한다. Ubuntu 24.04의 Python 3.12와 aiohttp를 사용한다. Windows에서는 파일 잠금에 필요한 `fcntl`을 지원하는 WSL 안에서 E의 FastAPI와 MOCK을 함께 실행한다. ROS 빌드는 생략해도 된다.

```bash
cd ros2_ws/src/mission_manager
DB="$(mktemp -d)/navigation.sqlite"
echo "$DB"
python3 -m mission_manager.navigation_mock --database "$DB" --scenario obstacle
```

터미널 2에서 지도 버전과 `ready`를 조회한 뒤 S1을 요청한다. 예제는 새 DB 기준이다.

```bash
BASE=http://127.0.0.1:18766/v1/navigation
curl -sS "$BASE/context"; echo
curl -sS "$BASE/commands" -H 'Content-Type: application/json' \
  -d '{"command_id":"A03","waypoint_id":"S1","map_revision":"classroom-example-01"}'
echo
for i in {1..11}; do
  curl -sS "$BASE/commands/A03"; echo
  sleep 0.5
done
```

`obstacle`에서는 약 1초 간격으로 다음 상태를 보낸다. 조회 시점에 따라 일부 상태를 건너뛸 수 있다.

`ACCEPTED → NAVIGATING → WAITING_OBSTACLE → NAVIGATING → ARRIVED`

- 같은 ID와 본문을 다시 보내면 기존 목표 UUID와 최신 영수증을 돌려준다. E는 요청 전에 ID를 저장하고 응답이 불확실하면 그 ID를 먼저 조회한다.
- 도착 뒤 HOME은 별도 동작이다. 아래 예제는 HOME을 새 ID로 접수한 직후 그 명령만 취소한다. 취소 요청에 본문을 보내지 않는다.

```bash
curl -sS "$BASE/commands" -H 'Content-Type: application/json' \
  -d '{"command_id":"A04","waypoint_id":"HOME","map_revision":"classroom-example-01"}'
echo
curl -sS -X POST "$BASE/commands/A04/cancel"; echo
sleep 3
curl -sS "$BASE/commands/A04"; echo
```

`CANCELING`은 취소 요청을 기록한 상태다. 가상 정지와 활성 목표·지연 송신 부재까지 확인하면 `CANCELED`가 된다. 취소는 비상정지 수단으로 쓰지 않는다.

## 다시 실행할 때

터미널 1에서 Ctrl+C로 종료한다. 같은 DB를 다시 열면 장부가 유지되고 합성 위치는 HOME으로 초기화된다. 진행 중이던 명령은 자동 재전송 없이 `REVIEW`에 잠긴다. 주행 상태를 저장하지 못했을 때도 저장소가 복구된 뒤 조회하면 `REVIEW`에 잠긴다. 취소·실패 보고와 현재 정지 관측이 서로 다르거나 정지를 확인할 수 없을 때도 `REVIEW`가 된다. 새 명령을 보내기 전에 기존 ID를 조회한다.

`CANCELED`·`FAILED` 또는 `REVIEW`로 잠긴 시험을 정리하려면 서버를 끈 상태에서 해당 ID를 지정한다. 다음은 위 A04 취소 예제에 이어 실행한다.

```bash
python3 -m mission_manager.navigation_mock --database "$DB" --confirm-idle A04
python3 -m mission_manager.navigation_mock --database "$DB" --scenario hold
```

복구 명령은 기존 전용 DB만 연다. `--confirm-idle`은 지정한 ID가 이미 보류 상태인 경우에만 적용한다. 중단된 시험에서 진행 상태가 그대로 남았다면 원래 MOCK 서버를 같은 DB로 다시 열어 해당 명령의 `REVIEW`를 먼저 확인한다. 잘못된 ID나 다른 지도 설정으로 미완료 명령을 종결할 수 없다.

취소·실패 결과는 유지한다. `REVIEW`는 `CLOSED_UNCONFIRMED`로 종결하며 도착으로 집계하지 않는다. 이 명령은 로컬 시험 전용이다. 웹에서 해제할 수 없다. 새 요청에는 새 ID를 쓴다. 실험을 처음부터 반복하려면 새 임시 DB를 사용한다.

| `--scenario` | 검증할 동작 |
|---|---|
| `arrive` (기본) | 가상 목표 수락 후 도착 |
| `obstacle` | 같은 목표로 장애물 대기 후 재개 |
| `hold` | 취소하거나 서버를 종료할 때까지 주행 상태 유지 |
| `not-ready` | 위치 미확인과 준비 미충족으로 신규 접수 차단 |
| `busy` | 물류 작업 점유로 신규 접수 차단 |

## 404가 계속되는 명령 ID 확인

접수 응답이 유실되면 E는 같은 ID를 보존하고 조회한다. 404만으로 미접수를 확정할 수 없다. **접수 영수증을 한 번이라도 받았다면 아래 명령을 실행하지 않는다.** 잠금을 유지하고 A의 서버 주소와 장부를 대조한다.

영수증이 없고 A의 원래 장부에도 ID가 없을 때만 다음 순서를 따른다.

1. E에 지연 전송이나 재시도가 없고 D에 진행 중인 목표나 대기 중인 송신이 없는지 대조한다. 물류 미션과 무적재 이동이 모두 비어 있는지 확인한다.
2. 로컬 MOCK 서버를 모두 종료한다. 터미널 1의 기존 `$DB`를 그대로 쓴다. 아래 `A05`는 대조를 마친 미접수 ID 예시다. `--reconciled`는 담당자가 확인을 마쳤다는 표시다.
3. 같은 장부에서 ID를 종결하고 서버를 다시 실행한다.

```bash
python3 -m mission_manager.navigation_mock --database "$DB" --retire-missing A05 --reconciled
python3 -m mission_manager.navigation_mock --database "$DB" --scenario hold
```

터미널 2에서 `curl -i "$BASE/commands/A05"`로 확인한다. 종결된 ID의 조회·이동·취소는 모두 HTTP 409와 `retired_command`를 반환한다. 뒤늦은 요청도 실행되지 않는다. 여기까지는 로컬 MOCK에서 A의 HTTP 응답을 확인한다. E 화면 연동 시 종결 결과가 표시되고 사용자가 새로 요청할 때만 새 ID가 생성되는지 별도로 확인한다.

## 회귀 검사

`ros2_ws/src/mission_manager`에서 실행한다. 테스트는 임시 DB와 로컬 HTTP만 사용한다.

```bash
python3 -m pytest -q test/test_navigation_{commands,http,examples,mock}.py \
  test/test_nav_result_integrity.py test/test_robot_owner.py
```
