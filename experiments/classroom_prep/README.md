# 강의실 첫 주행 전 준비

**목표는 순정 Waffle Pi 한 대로 HOME에서 S1까지 갈 준비를 하는 것이다.** 적재함, 상판, 기둥과 적외선 센서가 없는 단계다. 오늘은 기체를 움직이지 않는다. 도구는 파일과 모의 입력을 사용한다. A·D 서비스 시험은 로컬에서 격리된 Jazzy 노드를 실행한다.

## A · 실차 전 확인

1. C·D가 작성한 [정지 점검표 검토](stationary_review.md)에서 미확인 항목을 추린다. 실제 제동은 별도 후속 항목이다.
2. [지도 대조](map/README.md)로 B의 왕복 입력과 D의 검사 결과가 같은 원본인지 확인한다.
3. [A·D 연동 검사](dispatch/README.md)로 HTTP 접수부터 D의 가짜 Nav2 수락·도착 보고까지 확인한다. [E·A 통합 MOCK](operator/A1_MOCK.md)으로 물류와 무적재의 동시 점유를 점검한다.

4. [통합 서버](dispatch/UNIFIED_MOCK.md)에서 E의 물류 실행과 D로 전달되는 무적재 요청을 같은 장부에서 처리한다. 두 방향의 점유, 송신 직전 점검과 최종 보고 유실을 확인한다.

## 담당별 준비

| 담당 | 먼저 할 일 | 넘길 결과 |
|---|---|---|
| C 이현수 | [정지 상태 점검](stationary.md)에서 기체와 공용 PC 관측을 구분한다. | D와 A에게 [점검표](stationary.csv), 이상이 있는 항목의 출력과 미확인 목록 |
| D 홍근태 | [지도 파일 검사](map/README.md)와 공용 PC의 TF, Cartographer 준비 상태를 확인한다. | A와 B에게 SIM 검사 결과, 정식 지도 파일명 규칙과 [좌표 양식](map/waypoints.template.txt) |
| B 정지호 | 같은 SIM 지도에서 [NavFn Dijkstra 양방향 입력](map/README.md)을 만든다. | A와 D에게 해시 대조 결과, `scenario.yaml`과 측정 전 `results.template.csv` |
| E 강연주 | [요청 예제 13건](operator/examples.json)을 읽어 무적재 목적지 화면의 로컬 MOCK을 준비한다. | A에게 [상태별](operator/README.md) 화면과 중복·지연·연결 끊김 검증 결과. [기존 관제 질문 9건](e-review.md) 참고 |
| A 윤현수 | 네 결과의 환경과 버전을 대조하고 다음 시험을 결정한다. | 미확인 항목과 현장에서 다시 확인할 조건. 자동 승인 없음 |

[공항 SIM과 정지 관측 도구의 확인 결과](integration.md)에서 기존 동작과 현장 미확인 항목을 구분한다. [강의실 ② 주행 기록](../classroom_sim/2026-12-15/README.md)에서 S1의 Nav2 피드백과 월드 좌표를 대조할 수 있다.

## 각자 시작하기

저장소 루트에서 실행한다. 작업 중인 변경을 보존하고 병합된 `main`에서 시작한 커밋을 기록한다. 아래 예시는 로봇, ROS 데몬, 지도 서버가 필요 없다. Python 3.12와 PyYAML, Pillow, pytest를 사용하며 E 예제는 표준 라이브러리만으로도 실행할 수 있다.

```bash
# D · ② 우회 SIM 자료를 읽어 지도와 좌표의 적합성만 확인
p=experiments/classroom_sim/2026-12-14/planning
python3 experiments/classroom_prep/map/check_map.py "$p/maps/board_detour.yaml" "$p/waypoints.yaml"

# B · 두 방향의 입력 파일과 빈 결과표 생성, 경로 계획은 실행하지 않음
dest="$(mktemp -d)/pair"
python3 -m experiments.classroom_prep.map.prepare_pair --sim-example "$dest"
echo "$dest"
python3 -m pytest -q experiments/classroom_prep/map experiments/path_planner/tests

# E · 요청, 재조회와 상태 전이의 입력 예제
python3 experiments/classroom_prep/operator/examples.py
python3 -B -m unittest discover -s experiments/classroom_prep/operator -v
```

B·D는 `sha256`의 지도 YAML, PGM, 지점 YAML 세 값이 모두 같은지 대조한다. 지점의 방향은 입력에서 라디안, B의 계획 양식에서는 도 단위다. SIM 좌표나 공용 PC의 과거 확인용 지도 `lidar_check`를 실측값으로 쓰지 않는다. 실제 지도를 받으면 [외부 파일 입력 절차](map/README.md)를 따른다.

## 합류 후 순서

1. C·D와 [Gate 0](../../docs/SIM_TO_REAL.md)의 준비 상태를 현장에서 재확인한다. 미확인 항목은 담당자와 해결하고, 승인 후에만 저속 제동 시험으로 넘어간다.
2. 정식 매핑과 지점 실측 뒤 D의 위치 추정과 TF, B의 양방향 계획 결과 및 C의 비용표를 같은 지도 버전으로 대조한다. 계획 거리는 실제 주행 거리와 구분한다.
3. 첫 단일 목표 시험과 HOME 복귀는 각각 정지 상태와 현장 승인을 확인한다. E의 무적재 [HTTP 계약](../../docs/REAL_NAVIGATION_API.md)은 현재 MOCK에서만 검증한다. 실제 미션 소유권, 상태 복구, 정지 확인과 승인 경로를 A·C·D·E가 합의하기 전까지 실차 명령에 연결하지 않는다.

결과를 넘길 때는 **담당 · 실행 환경 · 기준 커밋 · 확인 결과 · 증거 위치 · 미확인 항목**을 적는다. 실차 지도와 장비 주소, 개인 정보, 원본 DB는 공개 저장소에 올리지 않는다.
