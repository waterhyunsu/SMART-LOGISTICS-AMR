# OpenCR 내장 버튼 USB 관측 전용

**오프라인 빌드만 확인했다.** 이 스케치는 Waffle 펌웨어와 별개다. 구동 승인·토크 제어·정지 기능이 없다. 공개 Waffle 원본에는 버튼으로 모터를 시험하는 경로가 있다. 설치본과의 일치 여부도 [미확인]이므로 기존 펌웨어에서 버튼 시험을 진행하지 않는다.

USB CDC가 열리면 [스케치](button_probe.ino)가 매 회차 50ms를 기다리며 아래 형식으로 출력한다. 예시는 합성값이다.

```text
MOVEIT_BUTTON_PROBE_V1 ms=150 raw=2 SW1=0 SW2=1
```

`ms`는 보드 가동 시간(ms), `raw`는 `getPushButton()` 한 번의 반환값이다. SW1은 비트 0, SW2는 비트 1이다. 두 핀을 순차적으로 읽는다. 눌림 극성을 가정하거나 접점 튐을 보정하지 않는다. 짧은 변화와 USB 전송 지연·누락을 구분할 수 없다. 표식은 출력 식별용이다.

## 장치 없는 재현

`PROBE_TOOLS`에 다음 항목을 갖춘 로컬 폴더를 지정하고 저장소 루트에서 실행한다.

- `arduino-cli` 1.3.1, 인덱스와 기본 도구를 갖춘 `data/` 및 `downloads/`
- `OpenCR/`의 깨끗한 Git 사본 [68ec75d8a400949580ecf263e0105ea9743b878e](https://github.com/ROBOTIS-GIT/OpenCR/tree/68ec75d8a400949580ecf263e0105ea9743b878e)
- `tool/usr/bin/arm-none-eabi-*` GNU Arm 13.2.1 및 newlib

```bash
bash experiments/command_watchdog/board_interlock/button_probe/build.sh "${PROBE_TOOLS:?}"
```

[빌드 도구](build.sh)는 임시 폴더에 보드 링크와 별도 스케치북을 만들고 ARM 링크, 미해결 심벌, 시작 경로 및 표식을 검사한다. 출력 폴더의 `symbols.txt`와 `build/button_probe.ino.{elf,bin}`을 로컬에 남기고 BIN의 SHA-256을 표시한다. ARM64에서 플래시 58,924 B, 전역 변수 31,012 B를 확인했다.

## 부팅과 한계

고정 코어의 기본 `main`은 `hw_init()`에서 DXL 방향 핀(PC9)과 EEPROM을 초기화하고 `var_init()`에서 DIP와 LED도 설정한다. 전용 링크 옵션 `--wrap=main`은 시작 코드를 `__wrap_main`으로 연결한다. 여기서는 `bsp_init()`으로 HAL·클록·캐시·USB를 초기화하고 내장 버튼 두 핀만 INPUT으로 설정한다. DXL 전원·방향 핀과 모터 버스를 제어하지 않는다.

코어의 UART 객체·인터럽트 처리 코드와 USB 수신 조건에 따른 리셋 기능은 남는다. 부트로더 동작, 전원·토크 상태, 실제 USB 출력과 버튼 극성은 [미확인]이다. 전원 차단을 보장하지 않는다. 실물 검토는 A·C가 구동부 물리 분리와 복원 방법을 확인하고 별도 승인한 뒤로 남긴다.
