from contextlib import ExitStack

import pytest

from mission_manager.slot_input import BeamPair


class Pin:
    is_active = False
    closed = False

    def close(self):
        self.closed = True


def test_readings_settle_independently_and_expire_on_error():
    a, b = Pin(), Pin()
    pins = {17: a, 27: b}
    with ExitStack() as stack:
        pair = BeamPair(stack, lambda pin, *, pull_up: pins[pin] if pull_up else None)
        assert pair.read() == (None, None)
        assert pair.read() == (None, None)
        assert pair.read() == (False, False)
        a.is_active = True
        assert pair.read() == (None, False)
        a.is_active = False
        assert pair.read() == (None, False)
        a.is_active = b.is_active = True
        assert [pair.read() for _ in range(3)][-1] == (True, True)
        b.is_active = False
        assert [pair.read() for _ in range(3)][-1] == (True, False)
        a.is_active = None
        assert pair.read() == (None, False)
    assert a.closed and b.closed


def test_partial_open_closes_first_pin():
    opened = Pin()

    def factory(pin, *, pull_up):
        if pin == 27:
            raise OSError('unavailable')
        return opened

    with pytest.raises(OSError), ExitStack() as stack:
        BeamPair(stack, factory)
    assert opened.closed


def test_stalled_polling_forgets_both_debounce_histories(monkeypatch):
    now = 5.
    monkeypatch.setattr('mission_manager.slot_input.monotonic', lambda: now)
    with ExitStack() as stack:
        pair = BeamPair(stack, lambda pin, **kw: Pin())
        assert [pair.read() for _ in range(3)][-1] == (False, False)
        now += 1.
        assert [pair.read() for _ in range(3)] == [(None, None), (None, None), (False, False)]


def test_read_failure_never_becomes_empty():
    class Failure(Pin):
        @property
        def is_active(self):
            raise OSError('read failed')

    with ExitStack() as stack:
        pair = BeamPair(stack, lambda pin, **kw: Pin() if pin == 17 else Failure())
        assert [pair.read() for _ in range(3)][-1] == (False, None)
