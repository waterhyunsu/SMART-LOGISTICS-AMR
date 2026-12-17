# C·D 정지 점검표 검토

저장소 루트에서 [양식](stationary.csv)을 채운 UTF-8 CSV의 경로를 지정한다. Python 표준 라이브러리만 사용하며 원본을 변경하거나 ROS에 연결하지 않는다. 현장 원본은 저장소 밖에 둔다.

```bash
python3 experiments/classroom_prep/stationary_review.py "$HOME/stationary.csv"
python3 -m pytest -q experiments/classroom_prep/test_stationary_review.py
```

- `pre_brake`는 C·D 정지 점검 12건, `brake`는 별도 승인 후 저속 구동·실제 제동 1건이다. `counts`는 원판정별 건수와 누락 수다. `review`는 재확인할 항목과 사유, 원본 줄 번호를 담는다. 누락된 행의 줄 번호는 `null`이다.
- 앞 네 열로 항목을 구분한다. 판정은 `정상`, `PASS`, `미확인`, `UNKNOWN`, `실패`, `이상`, `FAIL`, `미실시`를 읽는다. 정상·PASS도 관측값이나 근거가 비었거나 비고에 미확인·무출력 등의 표현이 있으면 원문을 대조한다. 예를 들어 TF 변환 수신과 `/tf_static` 단발 출력 여부는 따로 확인한다.
- 종료 코드 1은 재확인 항목이 있다는 뜻이다. 2는 파일 오류, 머리글·열 수 불일치, 중복, 미등록 항목이나 판정 등으로 집계할 수 없는 경우다. 0은 이 검사에서 표시할 항목이 없다는 뜻이다.

**`motion_authorized`는 항상 `false`다.** 문구 검색으로는 기록의 맥락이나 실제 수신·정지 상태를 검증할 수 없다. [정지 점검 절차](stationary.md)와 [Gate 0 기준](../../docs/SIM_TO_REAL.md)에 따라 현장에서 C·D가 재확인하고 A가 별도로 승인한다.
