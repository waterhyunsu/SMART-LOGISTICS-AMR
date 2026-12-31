"""The SDK port is represented only by a read callback. No ROS or serial device."""
from struct import pack_into

import pytest


def response(word, *, phase=0x4d570204):
    data = bytearray(184)
    data[:8] = bytes.fromhex('00500200000005c8')
    pack_into('<I', data, 112, phase)
    pack_into('<H', data, 182, word)
    return list(data), 0, 0


def test_reports_need_the_matching_image_and_full_read():
    from stop_diagnostic import STOP_FIX_SHA256, BOOT_FIX_SHA256, decode
    old, _, _ = response(0)
    assert decode(old, 0, 0, opencr_sha256=BOOT_FIX_SHA256)['state'] == 'not_installed'
    assert decode(old[:174], 0, 0, opencr_sha256=BOOT_FIX_SHA256)['state'] == 'not_installed'
    data, _, _ = response(0xa55a)
    for image, payload, rc, err in (
            (None, data, 0, 0), (BOOT_FIX_SHA256, data, 0, 0), (STOP_FIX_SHA256, old, 0, 0),
            (STOP_FIX_SHA256, data[:174], 0, 0), (STOP_FIX_SHA256, data[:-1], 0, 0),
            (STOP_FIX_SHA256, data, -1, 0), (STOP_FIX_SHA256, data, 0, 1),
            (STOP_FIX_SHA256, [1, *data[1:]], 0, 0)):
        result = decode(payload, rc, err, opencr_sha256=image)
        assert result['state'] == result['left'] == result['right'] == 'unknown'


@pytest.mark.parametrize('word,state,result,left,right', [
    (0xa006, 'unconfirmed', 'prior_stop_unconfirmed', 'unknown', 'unknown'),
    (0xa002, 'unconfirmed', 'send_failed', 'unknown', 'unknown'),
    (0xa115, 'unconfirmed', 'no_bus', 'missing', 'missing'),
    (0xa439, 'unconfirmed', 'both_unconfirmed', 'residual_goal', 'moving'),
    (0xa527, 'unconfirmed', 'left_unconfirmed', 'invalid', 'zero'),
    (0xa158, 'unconfirmed', 'right_unconfirmed', 'zero', 'missing'),
    (0xa55a, 'zero_snapshot', 'zero_observed', 'zero', 'zero'),
])
def test_single_owner_read_only(word, state, result, left, right):
    from stop_diagnostic import STOP_FIX_SHA256, read_once
    port = object()

    class Reader:
        calls = 0

        def readTxRx(self, handle, board, address, length):
            assert handle is port and (board, address, length) == (200, 0, 184)
            self.calls += 1
            return response(word)

    owner = Reader()
    out = read_once(owner, port, opencr_sha256=STOP_FIX_SHA256, length=184)
    assert owner.calls == 1
    assert (out['state'], out['result'], out['left'], out['right']) == (state, result, left, right)
    assert out['motion_authorized'] is False and out['braking_verified'] is False


def test_inconsistent_status_or_word_cannot_report_zero():
    from stop_diagnostic import STOP_FIX_SHA256, decode
    for word in (0xa554, 0xb55a, 0xa05a, 0xa65a, 0xa55b, 0xa33a, 0xa119):
        assert decode(*response(word), opencr_sha256=STOP_FIX_SHA256)['state'] == 'unknown'
    raw, rc, err = response(0xa55a)
    for address in (112, 116, 148, 149):
        changed = raw.copy()
        changed[address] ^= 1
        assert decode(changed, rc, err, opencr_sha256=STOP_FIX_SHA256)['state'] == 'unknown'
    sample = response(0xa000, phase=0x4d570200)
    assert decode(*sample, opencr_sha256=STOP_FIX_SHA256)['state'] == 'no_fault_record'


def test_known_legacy_image_does_not_hide_truncation_or_timeout():
    from stop_diagnostic import BOOT_FIX_SHA256, read_once

    class Reader:
        calls = 0

        def readTxRx(self, *args):
            self.calls += 1
            if self.calls == 1:
                return response(0)[0][:174], 0, 0
            raise TimeoutError

    owner = Reader()
    for attempt in (1, 2):
        assert read_once(owner, None, opencr_sha256=BOOT_FIX_SHA256)['state'] == 'unknown'
        assert owner.calls == attempt


def test_lost_command_separates_host_bytes_motor_goals_and_cached_speeds():
    from stop_diagnostic import STOP_FIX_SHA256, decode

    data, rc, err = response(0xa449)
    data[150] = 1  # previous 0.01 m/s request
    for left, right in ((9, 7), (0, 0)):
        data[128], data[132] = left, right
        result = decode(data, rc, err, opencr_sha256=STOP_FIX_SHA256)
        assert result['last_request_nonzero'] is True
        assert result['zero_goals_observed'] is True
        assert result['left'] == result['right'] == 'moving'
        assert result['state'] == 'unconfirmed'
        assert not result['braking_verified'] and not result['motion_authorized']


def test_cleared_host_request_is_not_a_motor_reply():
    from stop_diagnostic import STOP_FIX_SHA256, decode

    for code, goals in [(0xa006, None), (0xa439, False), (0xa158, None), (0xa55a, True)]:
        result = decode(*response(code), opencr_sha256=STOP_FIX_SHA256)
        assert result['last_request_nonzero'] is False
        assert result['zero_goals_observed'] is goals
        assert not result['braking_verified']
    assert decode(*response(0xa449), opencr_sha256=None)['zero_goals_observed'] is None


@pytest.mark.parametrize('word,state,goals', [
    (0xa449, 'unconfirmed', True),
    (0xa006, 'unconfirmed', None),
    (0xa55a, 'zero_snapshot', True),
])
def test_guarded_candidate_keeps_the_same_diagnostic_limits(word, state, goals):
    from stop_diagnostic import decode

    candidate = '12061baa9984a1f3fbac1660927afd2424ac9287ff54dd3396f366509721dec5'
    report = decode(*response(word), opencr_sha256=candidate)
    assert report['state'] == state and report['zero_goals_observed'] is goals
    assert not report['motion_authorized'] and not report['braking_verified']


def test_stand_reply_and_boot_watchdogs_in_one_read():
    from stop_diagnostic import STOP_FIX_SHA256, decode, read_once

    data, rc, err = response(0xa449)
    data[150] = 1
    data.extend((0, 11, 0, 0))
    stand = decode(data, rc, err, opencr_sha256=STOP_FIX_SHA256)
    assert stand['state'] == 'unconfirmed' and stand['zero_goals_observed'] is True
    assert stand['last_request_nonzero'] and stand['boot_diagnostic'] == 0xb00
    assert stand['boot_motor_config'] is None and stand['boot_config_matches'] is None
    data.extend((6, 4, 45, 1, 6, 4, 45, 1, 5, 5))

    class Reader:
        calls = 0

        def readTxRx(self, port, board, address, length):
            assert (board, address, length) == (200, 0, 198)
            self.calls += 1
            return data, rc, err

    owner = Reader()
    report = read_once(owner, None, opencr_sha256=STOP_FIX_SHA256)
    assert owner.calls == 1 and report['boot_config_matches'] is True
    assert report['boot_motor_config'] == ((1030, 45, 1, 5),) * 2
    assert not report['motion_authorized'] and not report['braking_verified']
    assert report['state'] == 'unconfirmed'
    del data[188:]
    assert read_once(owner, None, opencr_sha256=STOP_FIX_SHA256)['state'] == 'unknown'
    assert owner.calls == 2


@pytest.mark.parametrize('address,value', [
    (185, 10), (188, 5), (192, 5), (190, 37), (194, 46), (191, 3), (195, 3),
    (196, 0), (197, 255), (196, 4), (197, 6),
])
def test_boot_config_mismatch_never_validates_braking(address, value):
    from stop_diagnostic import STOP_FIX_SHA256, decode

    data, rc, err = response(0xa449)
    data.extend((0, 11, 0, 0, 6, 4, 45, 1, 6, 4, 45, 1, 5, 5))
    data[address] = value
    report = decode(data, rc, err, opencr_sha256=STOP_FIX_SHA256)
    assert report['boot_config_matches'] is False
    assert not report['motion_authorized'] and not report['braking_verified']
    for length in (185, 186, 187, *range(189, 198)):
        assert decode(data[:length], rc, err, opencr_sha256=STOP_FIX_SHA256)['state'] == 'unknown'


@pytest.mark.parametrize('word,left,right,goals', [
    (0xa446, 'moving', 'moving', True), (0xa456, 'zero', 'moving', True),
    (0xa546, 'moving', 'zero', True), (0xa536, 'residual_goal', 'zero', False),
])
def test_guarded_failed_normal_stop_retains_only_the_valid_first_read(word, left, right, goals):
    from stop_diagnostic import STOP_FIX_SHA256, GUARDED_SHA256, PARKED_SHA256, decode

    sample = response(word)
    result = decode(*sample, opencr_sha256=GUARDED_SHA256)
    assert decode(*sample, opencr_sha256=PARKED_SHA256) == result
    assert result['state'] == 'unconfirmed' and result['result'] == 'prior_stop_unconfirmed'
    assert (result['left'], result['right'], result['zero_goals_observed']) == (left, right, goals)
    assert not result['braking_verified'] and not result['motion_authorized']
    for other in (STOP_FIX_SHA256, '12061baa9984a1f3fbac1660927afd2424ac9287ff54dd3396f366509721dec5'):
        assert decode(*sample, opencr_sha256=other)['state'] == 'unknown'
    for malformed in (0xa556, 0xa046, 0xa516, 0xa426):
        assert decode(*response(malformed), opencr_sha256=GUARDED_SHA256)['state'] == 'unknown'


def test_unknown_image_never_starts_usb_query():
    from stop_diagnostic import read_once

    class Reader:
        def readTxRx(self, *args):
            pytest.fail('unknown firmware cannot select a safe diagnostic layout')

    for image in (None, '', 'a'*64):
        assert read_once(Reader(), None, opencr_sha256=image)['state'] == 'unknown'


def test_parked_recheck_before_motor_config_is_not_a_config_mismatch():
    from stop_diagnostic import STOP_FIX_SHA256, decode
    data, rc, err = response(0xa006)
    data += [0]*14
    data[184:188] = [0, 2, 0, 0]
    report = decode(data, rc, err, opencr_sha256=STOP_FIX_SHA256)
    assert report['boot_diagnostic'] == 0x200
    assert report['boot_motor_config'] is None and report['boot_config_matches'] is None
    assert report['state'] == 'unconfirmed'
    assert not report['motion_authorized'] and not report['braking_verified']
