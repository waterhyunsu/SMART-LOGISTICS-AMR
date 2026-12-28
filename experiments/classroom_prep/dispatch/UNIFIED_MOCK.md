# 한 A 서버에서 물류 실행과 무적재 주행 확인하기

**격리 MOCK 전용** · 순정 터틀봇과 공용 PC는 연결하지 않는다. 기체 구동·비상정지·실제 도착 오차를 확인할 수 없다.

| 요청 | 실제로 지나는 경로 |
|---|---|
| 주문 등록·물류 실행 | E FastAPI → A의 물류 HTTP 경로 → 같은 점유 장부 → 합성 물류 미션 |
| S1·HOME·취소 | E가 사용할 HTTP 요청 → 같은 A 장부 → D 서비스 → 가짜 Nav2 및 합성 오도메트리 |

물류와 무적재는 같은 합성 위치와 SQLite 점유 장부를 사용한다. 물류 실행 중에는 물류 모사가 위치를 갱신하고, 무적재 중에는 가짜 Nav2가 **무적재 목표만** 받는다. 합성 오도메트리의 수신 시각은 별도로 검사한다. 브라우저는 E에만 연결한다. 직접 HTTP 호출은 화면과 별도로 서버 거절을 확인할 때 사용한다.

## 한 번에 검증

Ubuntu 24.04, ROS 2 Jazzy, 시스템 Python 3.12, aiohttp, Pillow, PyYAML이 필요하다. 저장소 루트에서 [워크스페이스 빌드](README.md#로컬에서-재현하기)를 먼저 마친다. 새 시험용 가상환경을 쓰며 사용자 셸의 설정은 바꾸지 않는다.

```bash
T="$(mktemp -d)"
python3 -m venv --system-site-packages "$T/venv"
"$T/venv/bin/python" -m pip install -r web_control/requirements.txt aiohttp
VIRTUAL_ENV="$T/venv" bash experiments/classroom_prep/dispatch/run_mock.sh --with-web
```

`--with-web`은 E FastAPI가 없으면 실패한다. 기본 `run_mock.sh`는 시스템 Python에 E 의존성이 없을 때 웹 연동 사례를 건너뛴다. 출력 첫 줄의 임시 폴더에서 `mock.xml`을 확인한다.

| 확인할 상황 | 판정 |
|---|---|
| 무적재 선점 중 물류 실행 | 주문 등록은 가능하다. 물류 실행은 HTTP 200이어도 `outcome=rejected`, `reason=owner_busy`다. |
| 물류 선점 중 이동 또는 두 화면 동시 요청 | 물류가 먼저 점유하면 이동은 HTTP 409 `owner_busy`다. 동시에 요청해도 한쪽만 실행된다. |
| 중복, 구버전 지도, 송신 직전 점유 상실 | 같은 명령은 같은 UUID를 유지한다. 잘못된 지도나 점유 상실 시 Nav2 송신은 0회다. |
| 물류 실행 중 합성 위치가 오래됨 | 다음 이동과 새 인계를 막고 물류 점유를 유지한다. 위치가 다시 들어와도 자동 재개하지 않는다. [관제 복구 표시와 오프라인 확인](../operator/A1_MOCK.md#3-재시작과-정리)을 따른다. |
| S1 도착 | `ARRIVED`가 된 뒤 별도 ID로만 HOME을 요청한다. |
| 취소와 정지 | 취소를 두 번 눌러도 한 번만 전달한다. 정지 확인 뒤 `CANCELED`로 바뀌며 재승인 전까지 양쪽 실행을 막는다. |
| 최종 보고만 유실, 대기 중 재시작 | `REVIEW`로 잠근다. 같은 DB 재시작·중복 조회·늦은 성공으로 새로 출발하지 않는다. |

## 다섯 지점과 관제 화면

서버를 띄우는 터미널에서 위에서 만든 환경을 `source "$T/venv/bin/activate"`로 활성화한다. `run_unified_mock.sh`는 활성 환경의 Python 경로만 격리 환경으로 전달한다. 가상환경이 없으면 시스템 Python을 사용하므로 해당 환경에도 aiohttp가 필요하다. ROS 탐색 설정이나 외부 지도·서버 주소는 상속하지 않는다.

E의 [PR #61](https://github.com/waterhyunsu/SMART-LOGISTICS-AMR/pull/61) 화면이 포함된 경우 아래 명령으로 **터미널 1**을 대신하고, 터미널 2는 그대로 사용한다. PC는 `/`, 휴대폰은 `/handoff`에서 무적재 이동을 연다.

```bash
A_DB="$(mktemp -d)/a.sqlite"
bash experiments/classroom_prep/dispatch/run_unified_mock.sh "$A_DB" arrive --classroom
```

목적지는 S1·S2·G1·G2·HOME이다. 현재 지점과 적재 상태를 확인하고 한 번에 하나만 요청한다. 기존 2지점 시험의 물류 ID `PICKUP_1`과 `DROP_1`은 같은 시험 지도의 S1과 G1을 가리킨다. 5지점 모드에서는 공용 YAML의 ID를 직접 사용한다. 두 모드 모두 공개 SIM 입력만 읽는다. 실제 강의실 지도와 실측 지점은 [비공개 인수 절차](../map/README.md)를 따른다.

## PR 61에서 A가 확인한 항목

아래는 격리 MOCK 동작과 A의 제안이다. 실제 기체의 제동·도착·통신 단절 기준은 현장 검증과 담당자 합의가 남아 있다. 서버는 로컬 ROS 통신과 첫 위치 관측을 확인한 뒤 HTTP를 연다. 중단된 장부도 조회할 수 있도록 기동 시에는 미션 승인이나 점유 해제를 기다리지 않는다.

| 번호 | 판단과 확인 방법 |
|---|---|
| 1 | `/v1/state.robot`과 무적재 `current_pose`는 같은 좌표를 사용한다. 관측이 오래되거나 미완료 점유로 재시작하면 위치를 표시하지 않는다. 미확정 목표는 좌표가 목표와 같아도 도착으로 확정하지 않는다. |
| 2 | `--classroom`으로 다섯 지점을 선택한다. 실측 좌표는 D 인수 후 별도로 대조한다. |
| 3 | `recovery_reason`을 추가한다. `restart`는 점유가 남은 채 재시작, `readiness_lost`는 준비 근거 상실, `result_timeout`은 결과 대기 시간 초과, `review_required`는 기타 검토다. 원인이 없으면 null이다. 시간 초과만으로 결과 유실을 확정하지 않는다. 무적재 검토와 물류 `recovery_required`는 구분한다. |
| 4 | 합성 위치와 같은 목적지의 새 요청은 409 `not_ready`다. 같은 명령 ID의 조회·재요청에는 원래 영수증을 유지한다. |
| 5 | MOCK의 30초 제한을 유지한다. `REVIEW` 전이라도 최신 `can_cancel`이 참일 때만 취소한다. 검토로 잠기면 일반 취소·재출발은 막고 실제 종료·정지 여부를 따로 확인한다. 이 제한은 실차 정지 수단이 아니다. |
| 6 | 같은 관제 권한을 가정하는 로컬 MOCK은 다른 화면에서도 같은 활성 ID를 취소할 수 있다. REAL은 인증된 담당자 권한과 취소 이력 검증을 A·E가 합의할 때까지 보류한다. |
| 7 | 물류가 점유하면 409 `owner_busy`다. 그 외에도 적재·미확인·칸 이상이면 A가 무적재 요청을 409 `not_ready`로 막고 목표 송신 직전 재확인한다. |
| 8 | [오프라인 정리 절차](../operator/A1_MOCK.md#3-재시작과-정리)만 허용한다. E의 버튼으로 복구 잠금을 풀지 않는다. |
| 9 | 자동 동기화를 유지한다. 응답 유실 뒤 수동 재시도만 하면 2회, 자동 재시도와 겹치면 3회를 재현한다. 모든 시도에서 같은 인계 ID·미션·단계, 확정 기록 1건과 다음 칸 별도 인계를 확인한다. |
| 10 | 물류 복구 대기 중 새 주문은 409 `recovery_pending`이다. E에서 A 연결이 끊긴 동안 만든 미접수 주문도 같다. 이미 처리한 동일 주문만 기존 결과를 돌려준다. 무적재만 점유 중인 경우 주문 등록과 미션 실행은 구분한다. |
| 11 | E는 PR에 변경·검증 근거를 남기고 A가 [공용 현황](../../../docs/FIELD_STATUS.md)을 갱신한다. |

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
