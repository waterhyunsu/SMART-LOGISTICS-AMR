"""OpenCR v5 stationary connection-bit test. No command, torque or debug writes.

The PC echoes fresh challenges then stops replying. Only the device-side
process can increment register 19. Never infer brake performance from bit 15.
Use dedicated pipes for stdin/stdout, diagnostics on stderr.
"""
import json
import os
import secrets
import select
import struct
import sys
import time


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


class Stationary:
    def __init__(self):
        self.last = None
        self.bounds = None
        self.volts = []

    def check(self, image):
        require(len(image) == 174 and image[:8] == bytes.fromhex('00500200000005c8'),
                'unexpected model, firmware or ID')
        require(not any(image[i] for i in (14, 18, 26, 27, 59)) and
                image[148:150] == bytes((1, 1)), 'interlock')
        require(not any(image[128:136]) and not any(image[150:174]), 'nonzero state')
        cv = struct.unpack_from('<i', image, 42)[0]
        require(1120 <= cv <= 1300, 'voltage')
        self.volts.append(cv)
        stamp = struct.unpack_from('<I', image, 10)[0]
        require(self.last is None or 0 < stamp - self.last < 180, 'sample gap')
        self.last = stamp
        positions = struct.unpack_from('<ii', image, 136)
        if self.bounds is None:
            self.bounds = [(p, p) for p in positions]
        self.bounds = [(min(lo, p), max(hi, p)) for p, (lo, hi) in zip(positions, self.bounds)]
        require(all(hi - lo <= 2 for lo, hi in self.bounds), 'encoder excursion')
        require(image[15] in (0, 1), 'invalid connection flag')
        return image[15], image[19]


def echo():
    for index in range(6):
        token = sys.stdin.buffer.readline(34)
        require(len(token) == 33 and token[-1:] == b'\n', 'challenge')
        sys.stdout.buffer.write(token)
        sys.stdout.buffer.flush()
    # Remain connected but silent. No further receipts, including after expiry.
    time.sleep(1.5)


def challenge():
    token = secrets.token_hex(16).encode() + b'\n'
    start = time.monotonic()
    os.write(1, token)
    received = b''
    while len(received) < len(token):
        remaining = .1 - (time.monotonic() - start)
        if remaining <= 0 or not select.select([0], [], [], remaining)[0]:
            return False
        chunk = os.read(0, 34)
        if not chunk:
            return False
        received += chunk
    require(received == token and time.monotonic() - start < .1, 'unexpected receipt')
    return True


def observe(read, heartbeat, peer, now=time.monotonic, pause=time.sleep):
    guard = Stationary()
    previous = None
    for _ in range(12):
        active, value = guard.check(read())
        require(not active and previous in (None, value), 'another owner')
        previous = value
        pause(.025)
    for index in range(6):
        started = now()
        require(peer(), 'peer missing during setup')
        active, value = guard.check(read())
        require(value == previous and active == int(index > 0), 'heartbeat mismatch')
        require(now() - started < .1, 'expired peer')
        previous = (value + 1) % 256
        sent = now()
        heartbeat(previous)
        acknowledged = now()
        pause(.03)
    require(not peer(), 'expected peer silence')
    last_on = first_off = None
    while now() - sent < 1.2:
        before = now()
        active, value = guard.check(read())
        require(value == previous, 'unexpected refresh')
        if active:
            last_on = before - acknowledged
        else:
            first_off = now() - sent
            break
        pause(.012)
    require(last_on is not None and first_off is not None and .4 < last_on < first_off < .65,
            'connection loss not bounded')
    for _ in range(20):
        pause(.02)
        require(guard.check(read()) == (0, previous), 'reconnect without owner')
    return dict(connected_until_ms=round(last_on*1000, 2), down_by_ms=round(first_off*1000, 2),
                ticks=[hi-lo for lo, hi in guard.bounds], min_cv=min(guard.volts),
                motion_authorized=False, braking_verified=False)


def device():
    import fcntl
    import termios
    import dynamixel_sdk as sdk
    require(not os.isatty(0) and not os.isatty(1), 'requires supervised pipes')
    port = sdk.PortHandler('/dev/ttyACM0')
    require(port.setBaudRate(1000000), 'open failed')
    handler = sdk.PacketHandler(2.0)

    def read():
        data, comm, err = handler.readTxRx(port, 200, 0, 174)
        require(not comm and not err, 'read failed')
        return bytes(data)

    def pulse(value):
        comm, err = handler.write1ByteTxRx(port, 200, 19, value)
        require(not comm and not err, 'heartbeat failed')

    try:
        fcntl.ioctl(port.ser.fileno(), termios.TIOCEXCL)
        print(json.dumps(observe(read, pulse, challenge)), file=sys.stderr)
    finally:
        port.closePort()


if __name__ == '__main__':
    if sys.argv[1:] == ['--echo-six']:
        echo()
    elif sys.argv[1:] == ['--stationary-opencr-v5']:
        device()
    else:
        raise SystemExit('Specify a stationary diagnostic role')
