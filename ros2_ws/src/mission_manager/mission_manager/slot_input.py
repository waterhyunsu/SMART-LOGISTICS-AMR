"""Read two active-low IR receivers locally. No motor or ROS dependencies."""
import argparse
from contextlib import ExitStack
import json
from time import monotonic, sleep

PINS = (17, 27)  # BCM, physical 11 and 13
SAMPLE_SEC = 0.05
STABLE_SAMPLES = 3
STALE_SEC = 1.


class BeamPair:
    def __init__(self, stack, factory=None):
        if factory is None:
            from gpiozero import DigitalInputDevice
            factory = DigitalInputDevice
        self.inputs = []
        for pin in PINS:
            device = factory(pin, pull_up=True)
            stack.callback(device.close)
            self.inputs.append(device)
        self.previous = [None, None]
        self.counts = [0, 0]
        self.last_read = None

    def read(self):
        now = monotonic()
        if self.last_read is not None and not 0 <= now - self.last_read < STALE_SEC:
            self.counts = [0, 0]
        self.last_read = now
        result = []
        for i, device in enumerate(self.inputs):
            try:
                value = device.is_active  # With pull_up=True, LOW means blocked.
            except (OSError, RuntimeError):
                value = None
            if type(value) is not bool:
                value = None
            self.counts[i] = self.counts[i] + 1 if value == self.previous[i] else 1
            self.previous[i] = value
            # A transition is unknown immediately, never reuse an old reading.
            result.append(value if self.counts[i] >= STABLE_SAMPLES else None)
        if not 0 <= monotonic() - now < STALE_SEC:
            self.counts = [0, 0]
            return None, None
        return tuple(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gpio', required=True, action='store_true',
                        help='read BCM 17 and 27 on the local Pi')
    parser.parse_args()
    try:
        with ExitStack() as stack:
            pair = BeamPair(stack)
            while True:
                print(json.dumps({'occupied': pair.read()}), flush=True)
                sleep(SAMPLE_SEC)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
