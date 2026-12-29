# A·E 무적재 관제 연결 [초안-팀합의필요]

먼저 [현장 개발 현황](../../../docs/FIELD_STATUS.md)과 [A 시험 서버](README.md)를 확인한다. 이 연결은 한 구간씩 목적지를 요청하는 **같은 PC의 시험용 관제**다. 웹 조작만으로 구동 권한을 부여할 수 없다.

## 연결 범위

- `FieldConsole`은 브라우저에 임시 루프백 포트 하나와 별도 접속키를 제공한다. 인증 후 현재 모드, 지도 버전, 선택 가능한 지점, 명령 번호와 A 판정을 표시한다. 지도 좌표와 A의 서버 인증값은 브라우저로 보내지 않는다. 접속키는 탭 메모리에만 두며 새로고침 때 다시 입력한다.
- 현장 연결 함수 [control_session](field_runtime.py)은 별도 지정이 없어도 저장소의 `web_control.app.navigation`을 불러온다. E의 `register_navigation` FastAPI 경로 → `HttpNavigationClient` → A의 `FieldTransport` → `serve`로 접수·조회·취소를 처리한다. E 경로는 같은 프로세스 내부에서 호출한다. E의 기존 MOCK 화면, 물류 HTTP, 시연 조작 기능은 열지 않는다. 이 모듈이 없으면 현장 세션을 열지 않는다. 하위 구성요소 `FieldConsole`만 직접 생성하는 단독 시험에서는 E를 생략할 수 있다. 모드·지도·인증 대조가 실패하면 작업을 잠근다.
- 사용자 계정별 권한, 물리 휴대폰 접속, TLS, 실제 물류 데이터와 적재함 센서 연결은 [미확인]이다. 이 임시 포트를 외부에 공개하지 않는다. A의 독립 관측에서 물류 점유를 확인할 수 없으면 승인을 보류한다. 관제 화면의 이동 취소는 물리적 비상 정지 기능을 대신할 수 없다.

## 한 구간 처리 순서

1. A가 확인한 정차 위치와 지점 목록만 웹에 표시한다. 운영자는 목적지를 선택해 **이동 요청 등록**을 누른다. 이때 아직 A에 목표가 제출되지 않는다.
2. 서버는 명령 ID·지점·지도 버전을 SQLite에 먼저 저장한다. 중복 선택은 같은 ID를 반환한다. 다른 대기 요청이 있으면 먼저 철회해야 한다. A 현장 담당자는 `console.pending()`과 화면의 ID·목적지, 원본 지도 버전, 현재 준비 상태를 직접 대조한다.
3. 현장 판정이 충족될 때만 로컬 담당자가 해당 요청 하나를 승인할 수 있다. 계획이 필요한 구간은 최초 계획 ID와 경로, 실제 확인한 단조 시각을 그대로 전달한다. `console.grant_and_submit(proposal, owner.grant, plan_id=..., path=..., plan_stamp=...)`는 승인된 요청을 바로 보내고 Future를 돌려준다. ROS 관측 루프를 기다리게 하지 않는다. 기존 짧은 구간은 `console.grant(proposal, owner.grant)` 뒤 화면에서 별도 전송할 수 있다. 기존 2초 승인과 180ms 계획·관측 만료 조건을 유지한다. 만료 후 시각만 덮어쓰거나 같은 명령을 자동 재승인하지 않는다.
4. 전송 직전 장부를 먼저 갱신한다. 답변이 사라지거나 브라우저가 다시 접속하면 기존 ID로만 조회한다. 접수와 주행, 취소 처리와 정지 완료를 구분한다. A가 접수한 뒤 최초 전송 응답이나 조회가 지연되더라도 다른 탭에서 취소를 요청할 수 있다. 서버는 취소 요청끼리만 순서를 지키고 매번 A의 활성 ID와 취소 가능 여부를 확인한다. 같은 목표의 낮은 응답 버전이나 변경된 목표 UUID는 신뢰하지 않는다. 응답 버전이 높아도 종료된 목표의 재활성화, 취소 처리 중 주행 복귀, 검토 대기 중 늦은 도착 통지는 차단한다. 같은 응답을 재조회할 때 A의 관제 장부는 다시 쓰지 않는다. A가 확인한 도착 뒤 HOME은 별도 ID·승인이 필요한 새 요청이다.
5. 관제 서버 재시작 시 접속키와 승인 정보는 사라진다. 같은 비공개 장부에서 이전 명령을 다시 조회한다. A의 재시작이나 결과 불명으로 잠긴 경우 장부 삭제로 풀지 않는다. 종료 시 A의 정지·철회와 `owner.close()`를 별도로 수행한다.

### 애플리케이션에 연결

`owner`는 A가 이미 구성한 `FieldNavigation`, `revision`은 그 소유자가 사용하는 지도·지점 버전이다. `journal`은 저장소 밖의 전용 비공개 SQLite 경로이며 A 명령 장부나 운영 중인 E 물류 DB와 섞지 않는다. 다음은 하위 구성요소를 따로 연결하는 예다. 현장 세션은 이미 이 경로를 구성하므로 별도 서버를 중복 실행하지 않는다.

```python
from web_control.app import navigation as e_navigation
from experiments.classroom_prep.real_field.server import FieldSession, serve
from experiments.classroom_prep.real_field.web_control import FieldConsole

with serve(FieldSession(), navigation=owner) as link:
    with FieldConsole(*link, mode=owner.mode, revision=revision, database=journal,
                      e_navigation=e_navigation) as console:
        with console.serve() as (port, operator_secret):
            run_local_session(console, port, operator_secret)
```

`run_local_session`은 호출자가 제공하는 현장 세션이다. 로컬 운영자만 `http://127.0.0.1:<port>/`를 열고 접속키를 입력한다. 접속키를 URL·로그·코드에 넣지 않는다. 매번 `pending()`을 자동 승인하는 루프를 만들지 않는다. 사용자 조작을 받는 HTTP에는 승인, 안전 상태 설정, 좌표, 계획, 속도 입력 경로가 없다.

## 오프라인 검증

저장소 루트에서 Python 3.12 및 웹 의존성을 준비한다. 기본 검사는 A의 시험 서버와 합성 입력만 사용한다. 실제 이동 명령 포트는 열지 않는다.

```bash
python3 -m pytest -q experiments/classroom_prep/real_field/test_web_control.py
```

E #61 원본을 별도로 대조하려면 로컬에 해당 Git 개체가 있는지 확인하고 아래처럼 **새 임시 폴더**에만 복사한다. 브라우저 검사는 Playwright와 Chromium이 설치된 검사 환경에서만 켠다.

```bash
set -eo pipefail
umask 077
work=$(mktemp -d)
git archive 1bc7020ecd4171e86c72fa11b8007ef11348a79f web_control | tar -xf - -C "$work"
unset NAV_MAP_FILE NAV_STOPS_FILE NAV_A_URL
export PYTHONPATH="$work/web_control:$PWD:$PWD/ros2_ws/src/mission_manager:$PYTHONPATH"
export WEB_CONTROL_NO_APP=1 MOVEIT_TEST_E_NAVIGATION=1 MOVEIT_TEST_FIELD_BROWSER=1
python3 -m pytest -q experiments/classroom_prep/real_field/test_web_control.py
```

- E 주입 시 E의 장부에서 출발과 복귀가 각각 한 번씩 접수됐는지도 확인한다. 단독 A와 E 각각에서 동시 제출, 응답 유실, 취소, 늦은 조회, 통신 복구, 서버 재시작, 물류 점유와 위치 만료를 검사한다.
- 780×360과 1366×768 브라우저 검사에서는 등록 후 새로고침·재로그인, 물류 점유 중 잠금과 해제, 로컬 승인, 전송, 주행 표시, 오프라인 잠금, 재접속, 취소를 확인한다. 전송과 취소를 포함한 전체 쓰기 요청은 3건이다. 모두 합성 BENCH다.
- ARM64 UTM에서 E #61 사본을 연결한 경우와 A 단독에서 각각 HTTP 15건이 통과했다. 최초 제출 응답, 중복 제출에 대한 조회, 일반 조회를 하나씩 지연시켜 취소 요청과 모의 구동부의 철회가 먼저 처리되는지 확인했다. E 연결 시에는 제출 응답 전 내부 갱신도 지연시켰다. 늦게 온 접수 응답은 취소 상태를 덮어쓰지 못했고 E의 전송 횟수도 한 번으로 유지됐다. 앞선 E 연결 브라우저 검사 2건도 통과했다.
- REAL 형식의 접수·취소 검사는 메모리에 만든 지도·지점과 모의 드라이버만 사용한다. 모드 불일치 및 승인 전 거절을 확인하고 명령 접수 직후 **목표 전달 전에** 취소한다. 실차 계측이나 주행 근거로 사용하지 않는다.


### 저장소에 병합된 E와 REAL 형식의 왕복 재현

ROS 2 Jazzy의 메시지 패키지와 웹 의존성을 불러올 수 있는 환경에서 저장소 루트 기준으로 실행한다.

```bash
python3 -m pytest -q experiments/classroom_prep/real_field/test_field_runtime.py -k e_http
```

합성 지도에서 HOME → G2 → HOME을 각 1.029m로 설정한다. 루프백 HTTP → E 무적재 경로 → A의 구간 계획 및 관측 검사 → Nav2Transport까지 실제 코드를 사용한다. Jazzy NavigateToPose 메시지를 받는 ActionClient와 관측·구동 장치는 모의 객체다. ROS 노드나 장치 연결 없이 합성 시계로 50ms 간격의 입력을 재생한다.

- 도착 영수증을 받아도 직전 목표 ID가 관측에 남아 있으면 복귀 계획을 시작할 수 없다. 활성 목표와 대기 송신이 없고 정지한 새 관측에서만 별도 HOME을 준비한다.
- 두 구간 모두 승인 전 제출을 거절하고 서로 다른 명령 ID와 목표 UUID를 사용한다. 복귀에는 두 번의 반회전이 포함된다. E 장부의 구간별 전송 횟수는 1이고 최종 상태는 각각 ARRIVED여야 한다.
- 이 검사는 실차 왕복, 실제 Nav2 결과, 보드 제동, 운영 사용자 인증 또는 E의 물류 실행을 검증하지 않는다.
