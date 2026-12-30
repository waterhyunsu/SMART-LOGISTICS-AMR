"""OpenCR 모터 감시 진단 전용. 실제 제동·재연결 확인이나 구동 승인에 쓰지 않는다.

저장된 SDK 응답에는 decode(data, comm, error, opencr_sha256=...)를 사용한다.
read_once는 기존 정지 진단의 단독 소유자가 같은 핸들로 174바이트 조회를
대체할 때만 쓴다. 포트를 열거나 #69 주행 중 별도 판독기를 실행하지 않는다.
이미지 해시는 설치 기록에서 대조한 값이어야 한다. 보드가 해시를 보내지는 않는다.
"""
from struct import unpack_from


BOOT_FIX_SHA256 = '40d411ef09b1f438ee33e2289baacdca8ba9f3eee979277fa0f95d5aa706d0d9'
STOP_FIX_SHA256 = 'b7c86d179a93103acae9f7ef9f37e210008f3af08e72f47c83434c022c63e423'
# 오프라인 후보의 모의 응답용이다. 실차 설치 이력은 별도로 대조한다.
GUARDED_SHA256 = '12061baa9984a1f3fbac1660927afd2424ac9287ff54dd3396f366509721dec5'
_IDENTITY = bytes.fromhex('00500200000005c8')
_INHIBITED = 0x4d570204
# bus_stop.hpp의 Result, Wheel 순서. 두 값이 0인 한 시점은 정지의 증거가 아니다.
_RESULTS = ('idle', 'pending', 'send_failed', 'timeout', 'unexpected', 'no_bus',
            'prior_stop_unconfirmed', 'left_unconfirmed', 'right_unconfirmed',
            'both_unconfirmed', 'zero_observed')
_WHEELS = ('unknown', 'missing', 'invalid', 'residual_goal', 'moving', 'zero')


def _report(state='unknown', result='unknown', left='unknown', right='unknown'):
    return dict(state=state, result=result, left=left, right=right,
                last_request_nonzero=None, zero_goals_observed=None,
                diagnostic_only=True, motion_authorized=False, braking_verified=False)


def _matches(result, left, right):
    """정지 수정본의 Stop::observe가 만들 수 있는 조합만 허용한다."""
    if result not in ('no_bus', 'left_unconfirmed', 'right_unconfirmed',
                      'both_unconfirmed', 'zero_observed'):
        return left == right == 'unknown'
    if 'unknown' in (left, right):
        return False
    if left == right == 'missing':
        return result == 'no_bus'
    if left == right == 'zero':
        return result == 'zero_observed'
    if left == 'zero':
        return result == 'right_unconfirmed'
    if right == 'zero':
        return result == 'left_unconfirmed'
    return result == 'both_unconfirmed'


def decode(data, comm, error, *, opencr_sha256):
    """주소 0부터 읽은 한 응답을 해석한다. 이전 응답이나 별도 조회와 합치지 않는다."""
    if (type(comm) is not int or comm or type(error) is not int or error
            or type(data) not in (bytes, bytearray, list) or len(data) not in (174, 184)
            or type(opencr_sha256) is not str):
        return _report()
    if type(data) is list and any(type(b) is not int or not 0 <= b <= 255 for b in data):
        return _report()
    raw = bytes(data)
    if raw[:8] != _IDENTITY:
        return _report()
    phase, event = unpack_from('<II', raw, 112)
    if not 0x4d570200 <= phase <= 0x4d570207:
        return _report()
    if opencr_sha256 == BOOT_FIX_SHA256 and not any(raw[182:]):
        return _report('not_installed')
    if opencr_sha256 not in (STOP_FIX_SHA256, GUARDED_SHA256) or len(raw) != 184:
        return _report()
    word, = unpack_from('<H', raw, 182)
    code, left, right = word & 15, (word >> 4) & 15, (word >> 8) & 15
    if word >> 12 != 0xa or code >= len(_RESULTS) or max(left, right) >= len(_WHEELS):
        return _report()
    result, left, right = _RESULTS[code], _WHEELS[left], _WHEELS[right]
    if not _matches(result, left, right):
        return _report()
    if result == 'idle':
        return _report('no_fault_record', result)  # 고장 기록 없음. 기체 정지 여부와 무관하다.
    if phase != _INHIBITED or event or any(raw[148:150]):
        return _report()
    state = 'zero_snapshot' if result == 'zero_observed' else 'unconfirmed'
    # 150..173 retain the host request. Only the fault word contains the
    # post-zero wheel replies. 128..135 may be frozen before the stop.
    report = _report(state, result, left, right)
    report['last_request_nonzero'] = any(raw[150:174])
    if 'residual_goal' in (left, right):
        report['zero_goals_observed'] = False
    elif all(w in ('moving', 'zero') for w in (left, right)):
        report['zero_goals_observed'] = True
    return report


def read_once(handler, port, *, opencr_sha256):
    """기존 Python SDK의 단일 읽기만 사용한다. 재시도·하트비트·제어 명령 없음."""
    try:
        data, comm, error = handler.readTxRx(port, 200, 0, 184)
        if len(data) != 184:
            return _report()
    except (OSError, ValueError, TypeError):
        return _report()
    return decode(data, comm, error, opencr_sha256=opencr_sha256)
