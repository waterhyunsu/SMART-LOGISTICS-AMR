"""시험용 A MOCK 실행: combined_mock_sensors.py 를 그대로 띄우되 미하역 알림 시계만 ALERT_SPEED 배로 돌린다.

30·60초 규칙과 제품 코드는 그대로다. ALERT_SPEED=10 이면 실제 3초에 30초, 6초에 60초가 된다 (기본 1 = 실제 시간).
"""
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "classroom"))
import combined_mock_sensors as tool  # noqa: E402

SPEED = float(os.environ.get("ALERT_SPEED", "1"))
_init = tool.mm.MockMissionManager.__init__


def _fast_init(self, *a, **k):
    _init(self, *a, **k)
    self._alert_clock = lambda: time.monotonic() * SPEED


tool.mm.MockMissionManager.__init__ = _fast_init

if __name__ == "__main__":
    tool.main()
