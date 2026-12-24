# 한 A 서버에서 물류 실행과 무적재 주행 확인하기

**격리 MOCK 전용** · 순정 터틀봇과 공용 PC는 연결하지 않는다. 기체 구동·비상정지·실제 도착 오차를 확인할 수 없다.

| 요청 | 실제로 지나는 경로 |
|---|---|
| 주문 등록·물류 실행 | E FastAPI → A의 물류 HTTP 경로 → 같은 점유 장부 → 합성 물류 미션 |
| S1·HOME·취소 | E가 사용할 HTTP 요청 → 같은 A 장부 → D 서비스 → 가짜 Nav2 및 합성 오도메트리 |

물류와 무적재 이동의 좌표계와 이동 모사는 각각 따로 둔다. 두 요청은 하나의 SQLite 장부에서 실행 권한을 확인한다. 가짜 Nav2는 **무적재 목표만** 받는다. 브라우저는 E에만 연결한다. 아래 직접 HTTP 호출은 E의 무적재 클라이언트를 대신하는 시험용이다. E의 로컬 `/navigate` 화면은 별도 확인 대상이다.

## 한 번에 검증

Ubuntu 24.04, ROS 2 Jazzy, 시스템 Python 3.12, aiohttp, Pillow, PyYAML이 필요하다. 저장소 루트에서 [워크스페이스 빌드](README.md#로컬에서-재현하기)를 먼저 마친다. 새 시험용 가상환경을 쓰며 사용자 셸의 설정은 바꾸지 않는다.

```bash
T="$(mktemp -d)"
python3 -m venv --system-site-packages "$T/venv"
"$T/venv/bin/python" -m pip install -r web_control/requirements.txt aiohttp
VIRTUAL_ENV="$T/venv" bash experiments/classroom_prep/dispatch/run_mock.sh --with-web
```

`--with-web`은 E FastAPI가 없으면 실패한다. 기본 `run_mock.sh`는 시스템 Python에 E 의존성이 없을 때 웹 연동 사례 3건을 건너뛴다. 출력 첫 줄의 임시 폴더에서 `mock.xml`을 확인한다.

| 확인할 상황 | 판정 |
|---|---|
| 무적재 선점 중 물류 실행 | 주문 등록은 가능하다. 물류 실행은 HTTP 200이어도 `outcome=rejected`, `reason=owner_busy`다. |
| 물류 선점 중 이동 또는 두 화면 동시 요청 | 물류가 먼저 점유하면 이동은 HTTP 409 `owner_busy`다. 동시에 요청해도 한쪽만 실행된다. |
| 중복, 구버전 지도, 송신 직전 점유 상실 | 같은 명령은 같은 UUID를 유지한다. 잘못된 지도나 점유 상실 시 Nav2 송신은 0회다. |
| 물류 실행 중 합성 위치가 오래됨 | 다음 이동과 새 인계를 막고 물류 점유를 유지한다. 위치가 다시 들어와도 자동 재개하지 않는다. [관제 복구 표시와 오프라인 확인](../operator/A1_MOCK.md#3-재시작과-정리)을 따른다. |
| S1 도착 | `ARRIVED`가 된 뒤 별도 ID로만 HOME을 요청한다. |
| 취소와 정지 | 취소를 두 번 눌러도 한 번만 전달한다. 정지 확인 뒤 `CANCELED`로 바뀌며 재승인 전까지 양쪽 실행을 막는다. |
| 최종 보고만 유실, 대기 중 재시작 | `REVIEW`로 잠근다. 같은 DB 재시작·중복 조회·늦은 성공으로 새로 출발하지 않는다. |

## E가 연결할 때

기존 A 단독 서버와 A-1 통합 서버를 먼저 종료한다. 아래 서버가 같은 로컬 포트 18766을 쓴다. 셸 스크립트는 도메인 96과 탐색 OFF를 설정하고 임의 네임스페이스 하나에 모든 ROS 노드를 둔다. 실제 지도를 입력받지 않는다.

**터미널 1 · A와 D**  새 시험마다 전용 DB를 사용한다. 재시작 복구를 확인할 때만 같은 DB 경로를 다시 쓴다.

```bash
A_DB="$(mktemp -d)/a.sqlite"
echo "$A_DB"
bash experiments/classroom_prep/dispatch/run_unified_mock.sh "$A_DB" arrive
```

- `arrive`는 약 3초 뒤 가짜 목표가 도착한다.
- `hold`는 주행을 유지한다. 수락 뒤 30초 이내에 취소해 정지 처리를 확인한다.
- `lost-result`는 가짜 Nav2가 성공해도 D의 최종 성공 보고만 누락한다. 장부는 수락 뒤 30초가 지나면 `REVIEW`로 바뀐다. 위치 표시만 보고 도착을 확정하지 않는다.

**터미널 2 · E**  위에서 만든 가상환경의 경로를 사용한다. [A-1 가이드](../operator/A1_MOCK.md)의 터미널 2만 실행해도 된다. 두 요청을 같은 A 주소에 연결한다.

```bash
export PYTHONPATH=ros2_ws/src/mission_manager:web_control
# T에 앞에서 생성한 임시 폴더의 절대 경로를 지정한다.
"$T/venv/bin/python" experiments/classroom_prep/operator/combined_web.py --database "$(mktemp -d)/e.sqlite"
```

**터미널 3 · 무적재 HTTP 예시**  E의 기존 관제와 인계 기능은 터미널 2에서 유지한다. 첫 요청 전 context가 준비될 때까지 기다린다. [A-1](../operator/A1_MOCK.md)의 `classroom-example-01` 대신 현재 응답의 지도 버전을 사용한다.

```bash
BASE=http://127.0.0.1:18766/v1/navigation
curl -fsS "$BASE/context"
REV="$(curl -fsS "$BASE/context" | python3 -c 'import json,sys; c=json.load(sys.stdin); print(c["map_revision"] if c["mode"]=="MOCK" and c["ready"] else "")')"
if [ -n "$REV" ]; then
  curl -isS "$BASE/commands" -H 'Content-Type: application/json' \
    -d "{\"command_id\":\"s1-01\",\"waypoint_id\":\"S1\",\"map_revision\":\"$REV\"}"
fi
curl -isS "$BASE/commands/s1-01"
```

`hold`에서 현재 명령이 `s1-01`이고 `can_cancel=true`인 경우에만 `curl -isS -X POST "$BASE/commands/s1-01/cancel"`로 취소한다. 이후 같은 ID로 조회한다. 응답이 없어도 자동으로 재송신하지 않는다. 종료는 E, A 순서로 Ctrl+C를 사용한다.

## 시간과 판정의 경계

- D의 접수와 Nav2 목표 수락을 모두 기다리는 기본 기한은 6초다. 둘이 확인된 시점부터 **최종 결과**를 기본 30초 기다린다. 중복 수락은 시계를 다시 시작하지 않는다. HTTP 요청이 없어도 A가 기한을 감시한다.
- 기한 안에 취소가 시작되면 [취소·정지 확인](README.md#단일-목표-취소와-정지-확인)에 별도 6초를 적용한다. E의 화면 응답 대기와 구분한다.
- 기한 초과는 **결과 미확인**이다. 자동 취소, 실제 정지, 점유 해제, HOME 복귀를 뜻하지 않는다. 관제는 기존 명령을 조회하고 수동 확인을 기다린다. 30초는 이 시험에서 선택한 값이다. 실제 제한 시간은 [P-015](../../../docs/DECISIONS.md) 협의 대상이다.

## REAL 전환 전 필요한 근거

현재 서버는 REAL 설정을 제공하지 않는다. 격리용 환경 검사를 해제해 실차에 연결하지 않는다.

| 담당 | 현장에서 대조할 내용 | 미확인 시 처리 |
|---|---|---|
| C·D | 정지 수단, 제어 주체, 시각·센서·TF, 속도 타입, 저속 제동 기록 | 정지 점검과 실제 제동 단계를 분리하고 다음 실행 보류 |
| D·A | 실측 지점을 포함한 지도 버전, AMCL, 비용지도, Nav2 준비 상태 | 신규 송신 금지. 이 MOCK의 같은 프로세스 내 비교는 실제 D의 지도 버전 전송을 대신할 수 없다. |
| A·D | 목표 UUID별 최종 보고, 실제 하위 동작 종료, 지연 송신 부재, 통신 단절 시 현장 대응 | 결과·정지가 불명확하면 점유 유지. 작업 취소는 비상정지 용도로 사용하지 않는다. |
| E·A | 인증된 연결과 실행 권한, 단일 명령 장부, 미전송 요청 대조 및 현장 재승인 | 새 명령 차단. 브라우저에서 임의로 잠금을 해제하지 않는다. |

실측 지도와 원본 DB는 공개하지 않는다. 순정 기체에서 [Gate 0~2](../../../docs/SIM_TO_REAL.md)를 별도로 확인한 뒤 관제 연결을 결정한다.

### 다중 주문 재계획 회귀검사

`run_mock.sh --with-web`은 [두 적재함 시나리오](test_p0_replan.py)도 실행한다. E HTTP 클라이언트, A 미션 장부와 C 최적화 함수를 연결한다. 이동 중 접수한 새 주문, 중복 접수, 오래된 계산 거부, 진행 작업 완료 뒤 순서 변경, 센서와 인계 확인 분리 및 별도 HOME을 검사한다. 다섯 지점 20방향 비용 입력과 이동·적재 신호는 합성이다. 실제 비용표와 휴대폰·기체 검증은 남아 있다.
