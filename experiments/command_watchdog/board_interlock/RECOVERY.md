# Waffle Pi OpenCR 공식 복구 파일 확인

**공식 복구본과 기체 보관본의 파일 일치를 확인했다.** 이 파일은 ROBOTIS가 배포한 TurtleBot3 ROS 2 Waffle 이미지다. 현재 기체에서 읽어낸 백업은 없다. 기체 응답 번호 5와 이전에 기체에 보관된 파일의 헤더만으로 설치본이 동일하다고 판단할 수 없다. 실물 복구와 복구 뒤 동작은 [미확인]이다.

## 출처와 검증값

[ROBOTIS 안내서](https://emanual.robotis.com/docs/en/platform/turtlebot3/opencr_setup/)의 ROS 2 배포 경로에서 [커밋 57ac580에 고정한 원본](https://github.com/ROBOTIS-GIT/OpenCR-Binaries/blob/57ac5807d07000b30bca0476b2ffefaca172e3d5/turtlebot3/ROS2/latest/opencr_update.tar.bz2)을 사용했다. 확인 당시 master의 Git blob과 동일했다. 원본 확장자는 bz2지만 압축 형식은 gzip이다.

| 파일 | 로컬에서 계산한 SHA-256 |
|---|---|
| `opencr_update.tar.bz2` | `df13eba4e915c6ab4ed225329c8a02ebd69cd5655675e9d60f72214c4d029518` |
| `opencr_update/waffle.opencr` | `99153fd9533ebe9c7b6ab3f4150ad60096fd0eacac72f7c20fabc658735090ad` |
| `opencr_update/opencr_ld_shell_arm` | `9ca99f1189532cc141e90a11d818404010268861fec67b68c76e07e38e81e6b6` |
| `opencr_update/opencr_ld_shell_x86` | `39181e88f36e5ca8176f921772e9b0180985442e2b8f9e30d2b1e5f90b24f4d1` |
| `opencr_update/update.sh` | `bdd54a78eef3182f2d40b5cf3573784de2e628c1815171fee01181b2a3dbbd22` |

- 원본은 359,119바이트다. GitHub의 Git blob 식별자 `aa51b25befecd2a6f0932baa45b0c01c86173671`와 대조했다. 별도 제조사 서명은 검증하지 않았다.
- [OpenCR 헤더 정의](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_develop/opencr_ld_shell/opencr_ld.h#L16-L28)로 확인한 값은 `0x5555AAAA`, `waffle`, `V230127R1`이다. 헤더 1,288바이트와 본문 138,692바이트를 합해 139,980바이트이며 선언한 본문 길이와 일치했다.
- 사본은 별도 폴더에 원본과 Waffle 이미지, Linux 로더 2개, 배포 스크립트와 안내서를 실행 권한 없이 보관한다. 사본 폴더에서 `sha256sum --check SHA256SUMS`로 파일을 다시 확인한다. 검증값이 다르면 사용을 중단한다. 임시 폴더는 재부팅 시 사라질 수 있다.

## 현장 확인 전에는 설치 보류

- 배포 스크립트는 aarch64에서 32비트 ARM hard-float 로더를 선택한다. 로컬 ARM64 UTM에는 해당 로더의 `/lib/ld-linux-armhf.so.3`가 없었다. 기체에서는 armhf 동적 로더 파일이 존재하며 공식 Waffle 파일과 ARM 로더의 해시가 원본과 일치했다. 공식 복구 실행은 [미확인]이다. 새 펌웨어 설치에는 원시 바이너리용 ARM64 로더를 별도로 사용했다. x86용 로더는 Linux x86-64다.
- A·C가 대상 보드와 포트, 원복 범위, 구동부 전원 차단과 안전한 작업 조건을 먼저 확인한다. 공식 이미지로 교체하면 실험용 잠금 기능을 전제로 할 수 없다. 모터 설정과 별도 저장 데이터도 이 사본으로 복구할 수 없다.
- 복구가 별도로 승인되면 제조사 안내서의 해당 모델 절차를 따른다. 정상 동작 중 보드 버튼으로 주행·회전이 시작될 수 있다. 정지 확인 단계에서 버튼 주행 시험은 제외한다. 보드 응답과 양륜 목표·실제 속도, 토크 상태를 다시 확인하고 독립 제동과 단절 후 정지 검증 전까지 주행을 보류한다.
