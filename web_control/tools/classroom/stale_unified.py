"""시험 전용: #56 통합 서버를 그대로 띄우되 SIGUSR1 이면 합성 위치만 2초 늙게(오래된 위치), SIGUSR2 면 정상.
A 코드는 수정하지 않는다 (test_logistics_latches_stale_pose 와 같은 방식으로 synthetic_motion.monotonic 만 바꿈)."""
import signal, sys, time
sys.path.insert(0, sys.argv[1])
from experiments.classroom_prep.dispatch import synthetic_motion, unified_mock
from aiohttp import web
AGE = [0.0]
real = time.monotonic
synthetic_motion.monotonic = lambda: real() - AGE[0]
signal.signal(signal.SIGUSR1, lambda *_: AGE.__setitem__(0, 2.0))
signal.signal(signal.SIGUSR2, lambda *_: AGE.__setitem__(0, 0.0))
with unified_mock.unified_app(sys.argv[2], scenario=sys.argv[3]) as app:
    web.run_app(app, host='127.0.0.1', port=18766)
