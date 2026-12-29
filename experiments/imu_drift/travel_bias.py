"""Short experimental yaw compensation. No motor or navigation authority."""
from math import isfinite, remainder, tau

from .parked_bias import ParkedBias


class TravelBias:
    """Fit once while stopped. During travel subtract only that fixed yaw slope."""

    # Retain all three measured angular rates for the raw/corrected join.
    still = False
    # Bound open-loop extrapolation to one trial. Never auto-renew on a stop.
    MAX_TRIAL_NS = 90_000_000_000

    def __init__(self):
        self.fault = self.rate = self.epoch = self.previous = None
        self._calibration = ParkedBias()

    def update(self, ns, angle, positions, velocities, gyro, acceleration):
        if self.fault:
            raise ValueError(self.fault)
        try:
            if self.rate is None:
                self._calibration.update(ns, angle, positions, velocities, gyro, acceleration)
                if self._calibration.rate is not None:
                    self.rate = self._calibration.rate
                    self.epoch = ns
                    self.previous = ns, angle
                    print(f'TRAVEL_FIT rate={self.rate:.7f}', flush=True)
                return 0.

            if (type(ns) is not int or len(positions) != 2 or len(velocities) != 2
                    or len(gyro) != 3 or not all(isfinite(v) for v in
                        (angle, *positions, *velocities, *gyro, acceleration))):
                raise ValueError('invalid travel sample')
            last_ns, last_angle = self.previous
            elapsed = ns - self.epoch
            gap = ns - last_ns
            if not 0 < gap < 180_000_000:
                raise ValueError('clock or sensor gap')
            if elapsed >= self.MAX_TRIAL_NS:
                raise ValueError('travel trial expired')
            if abs(remainder(angle-last_angle, tau)) > 4.0*gap*1e-9 + .01:
                raise ValueError('travel heading jump')
            self.previous = ns, angle
            return -self.rate * (elapsed * 1e-9)
        except ValueError as exc:
            self.fault = str(exc)
            raise


if __name__ == '__main__':
    from .ros_node import main
    main(args=[], fail_on_loss=True, travel_probe=True)
