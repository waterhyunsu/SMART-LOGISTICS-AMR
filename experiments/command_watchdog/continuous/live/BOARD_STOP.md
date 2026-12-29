# 받침 없이 확인할 수 있는 OpenCR 정지 근거

**판정 — 통신 감시 동작 확인, 바퀴 제동 미확인.** [12월 29일 정지 기록](../../../../docs/FIELD_STATUS.md)에서 공용 PC의 여섯 번째 응답 이후 기체가 하트비트 갱신을 멈췄다. 마지막 연결 관측과 첫 단절 관측은 첫 회차 488.54~523.08ms, 재시험 494.50~535.09ms였다. 이 구간은 연결 표시의 변화 시점이다. 양륜은 처음부터 정지해 있었고 엔코더 변동은 각각 1틱이었다. 재시험에서 단절 뒤 20개 표본 동안 재갱신이나 재연결은 없었다.

## 확인 범위

- [정지 진단](stationary_timeout.py)은 속도·토크·디버그 설정을 바꾸지 않고 하트비트만 갱신한다. PC 응답이 사라진 뒤에도 직렬 읽기를 계속해 연결 표시와 재갱신 유무를 본다. 실제 USB 단절이나 호스트 강제 종료는 시험하지 않았다.
- ROBOTIS의 [공개 펌웨어 기준값](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L101-L109)은 500ms다. [연결 판정](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L943-L968)은 디버그 모드가 꺼진 상태에서 하트비트 값의 변화를 본다. 원격 PC가 멈춰도 다른 프로세스가 하트비트를 갱신하면 연결이 유지될 수 있다. 설치된 바이너리와 공개 소스의 일치 여부는 [미확인]이다.
- 연결이 사라지면 [모터 루프](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L614-L637)가 ROS 명령에서 유래한 내부 목표를 0으로 만든다. 버튼·조종기 입력은 별도로 합산하며 모터 연결 상태에 따라 전달한다. [명령 레지스터](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp#L812-L822)를 읽어도 이 내부 목표나 양륜의 실제 정지는 입증되지 않는다.

## 다음 판정

정지 상태에서 모터를 구동하지 않고 얻을 수 있는 추가 근거는 설치 이미지의 출처 대조와 보드 출력의 독립 관측이다. 구동부를 분리한 시험 장비에서 출력이 0으로 바뀌는지 확인하더라도 실제 제동 거리와 정지 시간은 여전히 미확인이다. 정지 진단 결과로 `braking_verified`, `brake_verified`, `comm_loss_verified` 또는 구동 승인을 켜지 않는다.

현장 판정에는 통신과 독립된 정지 수단, 단절 전 양륜 회전 근거, 마지막 정상 명령과 단절 시각, 양륜 속도·엔코더의 연속 정지, 외부에서 관측한 바닥 제동 거리, 재연결 후 무승인 재출발이 없다는 기록이 필요하다. [실물 판정 범위](../../README.md#실물-판정-범위)를 따른다.

## 12월 29일 추가 대조

정지 상태에서 PC가 여섯 번 응답하고 침묵한 뒤 기체가 하트비트 갱신을 중단했다.
57개 표본에서 마지막 갱신 뒤 485.52ms까지 연결, 515.97ms까지 첫 해제를 관측했다.
이후 20개 표본도 연결 0과 동일한 카운터를 유지했다. 양륜 위치 변동 폭은 1틱·0틱, 최저 전압은 11.76V였다.
속도·토크·디버그 명령을 쓰지 않았다. USB는 읽기용으로 유지했다.

[BoardLease](../sdk_leg.hpp)에 해당 기록을 오프라인으로 대입했다.
마지막 갱신 뒤 이미 정지 확인을 받았다고 가정한 경우에만 정상 해제가 성립했다.
같은 기록에서 정지 확인을 빼거나 연결 재상승, 카운터 변경, 잔류 명령, 한쪽 회전 신호를 각각 넣으면 거부했다.
연결을 계속 1로 고정한 대조에서는 만료가 성립하지 않아 [REAL 종료 처리](../local_link.hpp)가 해제할 수 없다.
이 로직은 해제 순서를 검사한다. 500ms 경계 자체는 정지 진단에서 따로 대조하며, 늦게 꺼진 표시만으로 제동 시점을 추정할 수 없다.
보드 내부 목표 잠금·재승인 후보와 실제 배포에 필요한 입력은 [모의시험 문서](../../board_interlock/README.md)에 정리했다.
