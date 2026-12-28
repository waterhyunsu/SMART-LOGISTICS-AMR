# E 무적재 관제와 A 현장 세션

[현장 관제 화면](web_control.html)은 같은 PC에서만 쓰는 무적재 한 구간용 화면이다. E의 [무적재 API](../../../web_control/app/navigation.py) 네 경로를 프로세스 안에서 호출하고, [FieldTransport](control_transport.py)가 A 서버의 모드와 지도 버전을 대조한다. 공개 웹 앱의 RUN_MODE는 계속 MOCK과 SIM만 받는다. REAL 물류 주문, 적외선 입력, 외부 단말 인증 및 실제 주행은 미검증이다.

## 연결 경계

`owner`는 이미 구성한 FieldNavigation 인스턴스다. `journal`에는 A 장부나 물류 DB와 분리된 전용 비공개 경로를 쓴다. 기존 현장 세션이 있다면 서버를 중복 생성하지 않는다.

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

마지막 함수는 호출자가 제공하는 로컬 세션이다. 담당자는 같은 PC의 `http://127.0.0.1:<port>/`에서 운영자 키를 입력한다. 키를 URL·로그에 남기거나 외부로 포트를 열지 않는다.

1. 운영자가 목적지를 선택해 요청을 등록한다. SQLite에 ID, 지점, 지도 버전을 먼저 저장한다.
2. A는 `console.pending()`과 현장 상태를 대조한다. 승인 권한은 로컬 담당자에게만 있다. 웹에 승인·센서 변경·속도 입력 API는 없다. 물류 점유가 있으면 후보 지점과 승인이 잠긴다. `reserve_logistics`와 `finish_logistics`는 같은 장부를 쓰는 로컬 연동용이며 실제 물류 앱 자동 연결은 별도다.
3. 승인 후 전송하고 응답이 사라지면 기존 ID로 조회한다. 취소 처리 중과 정지 확인을 구분한다. 재시작 시 다시 승인해야 하고 HOME도 별도 요청과 승인이 필요하다.
4. 기존 거리 제한과 관측 기한은 그대로다. 취소 버튼은 물리적 비상 정지를 대체하지 않는다. 종료 시 A 소유자는 별도로 정지와 종료를 처리한다.

## 오프라인 재현

Jazzy 환경과 빌드한 워크스페이스를 불러오고 웹 의존성과 Playwright Chromium을 준비한다. 저장소 루트에서 실행한다.

```bash
export PYTHONPATH="$PWD:$PWD/web_control:$PWD/ros2_ws/src/mission_manager:$PYTHONPATH"
export WEB_CONTROL_NO_APP=1 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
export MOVEIT_TEST_E_NAVIGATION=1 MOVEIT_TEST_FIELD_BROWSER=1
python3 -m pytest -q -rs experiments/classroom_prep/real_field/{test_web_control,test_e_field_roundtrip}.py
```

합성 지도와 모의 구동기·목표 수신기를 쓴다. REAL 형식의 파일 검증을 거쳐 HOME에서 S1·S2·G1·G2 중 한 곳으로 갔다가 관제를 다시 열고 HOME 요청을 따로 접수한다. 각 구간의 명령 ID와 목표 UUID가 다르고 E 장부의 전송 횟수가 1인지 확인한다. 실제 Nav2·모터·실측 지점을 사용하지 않는다.
