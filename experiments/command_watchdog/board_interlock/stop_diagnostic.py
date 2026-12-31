"""OpenCR 모터 감시 진단 전용. 실제 제동·재연결 확인이나 구동 승인에 쓰지 않는다.

저장된 SDK 응답에는 decode(data, comm, error, opencr_sha256=...)를 사용한다.
read_once는 기존 정지 진단의 단독 소유자가 같은 핸들에서 한 번만 쓴다.
포트를 열거나 #69 주행 중 별도 판독기를 실행하지 않는다.
이미지 해시는 설치 기록에서 대조한 값이어야 한다. 보드가 해시를 보내지는 않는다.
"""
from struct import unpack_from


BOOT_FIX_SHA256 = '40d411ef09b1f438ee33e2289baacdca8ba9f3eee979277fa0f95d5aa706d0d9'
STOP_FIX_SHA256 = 'b7c86d179a93103acae9f7ef9f37e210008f3af08e72f47c83434c022c63e423'
# 오프라인 후보의 모의 응답용이다. 실차 설치 이력은 별도로 대조한다.
FIRST_GUARDED_SHA256 = '12061baa9984a1f3fbac1660927afd2424ac9287ff54dd3396f366509721dec5'
GUARDED_SHA256 = 'bcd255246f18eb0da1a02986479e717b383d0237028dd82902e7dd60da1f658c'
PARKED_SHA256 = '329432ecfabad494f1a867d27c2cff59c3b174f28e70769d5c8e954d32b6a540'
_STOP_IMAGES = (STOP_FIX_SHA256, FIRST_GUARDED_SHA256, GUARDED_SHA256, PARKED_SHA256)
_READ_LENGTHS = (184, 188, 198)
_DEFAULT_LENGTH = object()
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
                boot_diagnostic=None, boot_motor_config=None, boot_config_matches=None,
                diagnostic_only=True, motion_authorized=False, braking_verified=False)


def _boot(report, raw):
    """부팅 점검 때의 모터 설정만 대조한다. 현재 감시 상태·제동 여부와 구별한다."""
    if len(raw) >= 188:
        report['boot_diagnostic'], = unpack_from('<I', raw, 184)
    if len(raw) == 198:
        # The watchdog probe starts at 0x300. Earlier zero-filled fields
        # cannot identify either motor or establish a configuration mismatch.
        if report['boot_diagnostic'] in (0, 0x100, 0x200) and not any(raw[188:198]):
            return report
        wheels = tuple((*unpack_from('<HBB', raw, 188 + 4 * i), raw[196 + i]) for i in (0, 1))
        report['boot_motor_config'] = wheels  # 순서대로 모델, 펌웨어, 운전 모드, 감시 단위
        model, firmware, mode, ticks = wheels[0]
        report['boot_config_matches'] = (
            report['boot_diagnostic'] == 0xb00 and wheels[0] == wheels[1]
            and model == 1030 and 38 <= firmware < 255 and mode == 1 and ticks == 5)
    return report


def _matches(result, left, right, image):
    """정지 수정본의 Stop::observe가 만들 수 있는 조합만 허용한다."""
    if result == 'prior_stop_unconfirmed' and image in (GUARDED_SHA256, PARKED_SHA256):
        return left == right == 'unknown' or (
            all(w in ('residual_goal', 'moving', 'zero') for w in (left, right))
            and not left == right == 'zero')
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
            or type(data) not in (bytes, bytearray, list) or len(data) not in (174, *_READ_LENGTHS)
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
    if opencr_sha256 == BOOT_FIX_SHA256 and not any(raw[182:184]):
        return _report('not_installed')
    if opencr_sha256 not in _STOP_IMAGES or len(raw) not in _READ_LENGTHS:
        return _report()
    word, = unpack_from('<H', raw, 182)
    code, left, right = word & 15, (word >> 4) & 15, (word >> 8) & 15
    if word >> 12 != 0xa or code >= len(_RESULTS) or max(left, right) >= len(_WHEELS):
        return _report()
    result, left, right = _RESULTS[code], _WHEELS[left], _WHEELS[right]
    if not _matches(result, left, right, opencr_sha256):
        return _report()
    if result == 'idle':
        return _boot(_report('no_fault_record', result), raw)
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
    return _boot(report, raw)


def read_once(handler, port, *, opencr_sha256, length=_DEFAULT_LENGTH):
    """기존 Python SDK의 단일 읽기만 사용한다. 재시도·하트비트·제어 명령 없음."""
    if type(opencr_sha256) is not str or opencr_sha256 not in (BOOT_FIX_SHA256, *_STOP_IMAGES):
        return _report()
    # Capture boot watchdog settings with the fault, never via a second read.
    if length is _DEFAULT_LENGTH:
        length = 184 if opencr_sha256 == BOOT_FIX_SHA256 else 198
    if type(length) is not int or length not in _READ_LENGTHS:
        return _report()
    try:
        data, comm, error = handler.readTxRx(port, 200, 0, length)
        if len(data) != length:
            return _report()
    except (OSError, ValueError, TypeError):
        return _report()
    return decode(data, comm, error, opencr_sha256=opencr_sha256)
