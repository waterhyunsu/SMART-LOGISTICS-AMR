"""PTY-only OpenCR stand-in for the Waffle Pi driver's DYNAMIXEL 2.0 reads/writes.

No hardware port or ROS graph is opened. Logs record packets received, not
physical motion. Wheel feedback is synthetic, with no dynamics or braking model.
"""
import math
import os
import pty
import select
import struct
import threading
import time
import tty

_HEADER = b"\xff\xff\xfd\x00"
_MARK = _HEADER[:3]
_ID = 200


def _crc_entry(byte):
    value = byte << 8
    for _ in range(8):
        value = ((value << 1) ^ (0x8005 if value & 0x8000 else 0)) & 0xffff
    return value


# Build once before the virtual board starts. Avoid eight Python iterations
# per byte while the SDK is waiting for a reply on the PTY.
_CRC_TABLE = tuple(map(_crc_entry, range(256)))


def _crc(data):
    """DYNAMIXEL Protocol 2.0 CRC-16, over the stuffed wire packet."""
    value = 0
    for byte in data:
        value = ((value << 8) & 0xffff) ^ _CRC_TABLE[(value >> 8) ^ byte]
    return value


def _status(data=b"", error=0):
    body = (bytes((0x55, error)) + data).replace(_MARK, _MARK + b"\xfd")
    wire = _HEADER + struct.pack("<BH", _ID, len(body) + 2) + body
    return wire + struct.pack("<H", _crc(wire))


class MockOpenCR:
    """Create a fresh PTY pair in a with block. Pass only board.port to the test."""

    def __init__(self, *, waffle_geometry=False, model_heartbeat=False):
        # Optional reference behavior for loss of every host process. Never
        # credit the host writer for a modeled firmware stop.
        self._model_heartbeat = model_heartbeat
        self._last_change = None
        self.firmware_stops = []
        self._waffle_geometry = waffle_geometry
        self.commands = []
        self.heartbeats = []
        self.wheels = []
        self.first_fault = None
        self.drop_writes = False
        self.drop_next_stop_ack = False
        self.delay_read = 0
        self.freeze_clock = False
        self.hold_wheels = False
        self._delayed = None
        self._velocity = (0, 0)
        self._position = [0., 0.]
        self._stop = threading.Event()
        self._memory = bytearray(256)
        self._memory[7] = _ID
        self._memory[148] = 1
        self._memory[149] = 1  # Mock torque flag only.
        struct.pack_into("<ii", self._memory, 42, 1220, 85)
        struct.pack_into("<f", self._memory, 80, 9.81)
        struct.pack_into("<f", self._memory, 96, 1.0)

    def set_mock_torque(self, enabled):
        self._memory[149] = int(enabled)

    def __enter__(self):
        if hasattr(self, "_thread"):
            raise RuntimeError("Use a fresh MockOpenCR for each test")
        self._master, self._slave = pty.openpty()
        try:
            tty.setraw(self._slave)
            self.port = os.ttyname(self._slave)
            self._start = time.monotonic_ns()
            self._updated = self._start / 1e9
            self._thread = threading.Thread(target=self._serve, daemon=True)
            self._thread.start()
            return self
        except BaseException:
            os.close(self._master)
            os.close(self._slave)
            raise

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()
        os.close(self._master)
        os.close(self._slave)

    def _expire(self, now):
        if self._last_change is None or now - self._last_change < .5 or self._memory[14]:
            return
        self._update_wheels(now)
        self._velocity = (0, 0)
        self._update_wheels(now)
        self._memory[15] = 0
        self._last_change = None
        self.firmware_stops.append(now)

    def _serve(self):
        pending = bytearray()
        while not self._stop.is_set():
            if self._model_heartbeat:
                self._expire(time.monotonic())
            # A slow reply must not block observation of earlier stop packets.
            if self._delayed and time.monotonic() >= self._delayed[0]:
                os.write(self._master, self._delayed[1])
                self._delayed = None
            if not select.select([self._master], [], [], .005 if self._model_heartbeat else .05)[0]:
                continue
            pending.extend(os.read(self._master, 4096))
            while len(pending) >= 7:
                start = pending.find(_HEADER)
                if start < 0:
                    del pending[:-3]
                    break
                del pending[:start]
                if len(pending) < 7:
                    break
                size = struct.unpack_from("<H", pending, 5)[0]
                if not 3 <= size <= 512:
                    del pending[0]
                    continue
                end = 7 + size
                if len(pending) < end:
                    break
                wire = bytes(pending[:end])
                del pending[:end]
                if wire[4] != _ID or _crc(wire[:-2]) != int.from_bytes(wire[-2:], "little"):
                    continue
                body = wire[7:-2].replace(_MARK + b"\xfd", _MARK)
                reply = self._handle(body[0], body[1:])
                if reply and select.select([], [self._master], [], .05)[1]:
                    os.write(self._master, reply)

    def _update_wheels(self, now):
        for index, speed in enumerate(self._velocity):
            self._position[index] += speed * (now - self._updated) * 8
        self._updated = now
        struct.pack_into("<iiii", self._memory, 128, *self._velocity,
                         *(round(p) for p in self._position))

    def _handle(self, instruction, params):
        now = time.monotonic()
        memory = self._memory
        if self._model_heartbeat:
            self._expire(now)
        if instruction == 2 and len(params) == 4:
            address, length = struct.unpack("<HH", params)
            if not length or address + length > len(memory):
                return _status(error=4)
            us = (time.monotonic_ns() - self._start) // 1000
            if self.freeze_clock or self.delay_read:
                self.first_fault = self.first_fault or now
            if not self.freeze_clock:
                struct.pack_into("<I", memory, 10, (us // 1000) & 0xffffffff)
            # ROS2 OpenCR addresses 14/15 are debug and connection, not micros.
            if self._model_heartbeat:
                memory[15] = int(self._last_change is not None or bool(memory[14]))
            else:
                memory[15] = int(bool(self.heartbeats) and now-self.heartbeats[-1] < .5)
            self._update_wheels(now)
            self.wheels.append((now, *self._velocity))
            reply = _status(memory[address:address + length])
            if self.delay_read:
                self._delayed = (now + self.delay_read, reply)
                self.delay_read = 0
                return None
            return reply
        if instruction == 3 and len(params) >= 3:
            address = struct.unpack_from("<H", params)[0]
            data = params[2:]
            if address + len(data) > len(memory):
                return _status(error=4)
            if address == 150:
                if len(data) != 24:
                    return _status(error=5)
                linear, angular = struct.unpack("<i16xi", data)
                self.commands.append((now, linear, angular))
                self._update_wheels(now)
                if not self.hold_wheels or linear or angular:
                    if self._waffle_geometry:
                        # Match _update_wheels' 8 ticks/s per simulated register unit.
                        # Waffle Pi, 33 mm radius, 287 mm separation, 4096 ticks/turn.
                        unit = 8 * math.tau * .033 / 4096
                        self._velocity = tuple(round((linear + side*.1435*angular)*.01/unit)
                                               for side in (-1, 1))
                    else:
                        self._velocity = (linear * 25 - angular * 3, linear * 25 + angular * 3)
                if self._model_heartbeat and self._last_change is None and not memory[14]:
                    self._velocity = (0, 0)
            if address == 19:
                if self._model_heartbeat and len(data) == 1 and data[0] != memory[19]:
                    self._last_change = now
                self.heartbeats.append(time.monotonic())
            memory[address:address + len(data)] = data
            # Lost acknowledgment: the write may already have taken effect.
            if self.drop_next_stop_ack and address == 150 and not any(data):
                self.drop_next_stop_ack = False
                self.first_fault = self.first_fault or now
                return None
            if self.drop_writes and address == 150:
                self.first_fault = self.first_fault or now
                return None
            return _status()
        return _status(error=5 if instruction in (2, 3) else 2)
