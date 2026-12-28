"""Compare the PTY checksum with the original bitwise implementation."""
from experiments.command_watchdog.mock_opencr import _crc


def test_mock_packet_crc():
    for data in (b'', bytes(range(256)), bytes(174), b'\xff\xff\xfd\xfd' * 128,
                 *(bytes([i]) for i in range(256))):
        expected = 0
        for byte in data:
            expected ^= byte << 8
            for _ in range(8):
                expected = ((expected << 1) ^ (0x8005 if expected & 0x8000 else 0)) & 0xffff
        assert _crc(data) == expected
