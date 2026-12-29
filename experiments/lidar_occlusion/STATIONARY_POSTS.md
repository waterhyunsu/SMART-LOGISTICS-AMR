# 정지 상태에서 기둥 방향과 주변 반사 대조

[stationary_posts.py](stationary_posts.py)의 `report(scans)`는 센서에 고정된 방향별로 근접점과 양옆 광선을 대조한다. 보정된 거리나 주행 승인 신호를 발행하지 않는다. 원본 기록과 기체 치수는 비공개로 유지한다.

한 위치에서 한 센서로 연속 기록한 `base_scan` 전체 스캔을 넘긴다. 이동 여부와 발행자는 수집 단계에서 대조한다. ROS LaserScan 목록 또는 라디안·미터 단위의 `angle_min`, `angle_increment`, `range_min`, `range_max`, `ranges`, `stamp_ns`를 담은 사전 목록을 사용한다. 거리 배열에 누락된 값은 `None`으로 표현할 수 있다. 각도와 근접점만 남긴 자료로는 양옆과 중심을 비교할 수 없다.

```python
from experiments.lidar_occlusion.stationary_posts import report

summary = report(scans)
for name, evidence in summary['regions'].items():
    print(name, evidence)
```

| 결과 | 해석 |
|---|---|
| `in_band`, `boundary`, `residual` | 12/28 관측 범위와 일치한 점, 바깥쪽 1mm 경계점, 나머지 근접점. 세 값의 합은 최소 측정 범위 미만을 포함한 원본 양수 근접점 수다. |
| `recurring_sector` | 기록 전반·후반에 후보가 각각 최소 5회 관측됐다. 순서가 확인된 355° 이상, 2° 이하 간격의 스캔만 한 장에 한 표를 준다. 같은 위치의 고정 장애물도 이 조건을 만족할 수 있다. |
| `mixed_frames` | 후보와 다른 근접점이 같은 스캔에서 해당 방향 또는 양옆 10° 안에 함께 있었다. 기둥 옆 장애물과 다중 반사를 더 구분해야 한다. |
| `distant_flanks_only_frames` | 양옆에서 30cm보다 먼 유효 반사를 받았지만 중앙에는 후보 외의 유효 반사가 없었다. 보지 못한 중앙은 계속 미확인이다. |
| `survey_matches` | 별도 실측한 기둥 중심·지름·오차를 `supports`로 전달했을 때 [기하 검토](supports.py)의 단일 기둥·고립 반사 조건까지 충족한 후보 수다. |

## 현장 대조 순서

1. 전원이 차단된 상태에서 레이저 높이의 기둥과 배선 외곽을 실측한다. 추정 반사 거리로 기둥 지름과 오차를 역산하지 않는다.
2. 구동을 차단한 채 같은 위치에서 중심과 양옆 각각에 대해 좁은 표적 설치 전·설치 중·제거 후를 기록한다. [정지 표적 대조](target_compare.py)의 `stationary_target_contrast`로 표적이 실제로 검출됐는지, 분석 과정에서 가려지는지 따로 본다.
3. 중앙이 계속 보이지 않으면 다른 관측 위치 또는 독립 센서의 자료가 필요하다. 양옆 검출 성공은 중앙의 시야를 보증하지 않는다. 계측 자료와 외부 물체 대조가 갖춰져도 실제 정지 경로의 변경은 별도 검토 대상이다.
