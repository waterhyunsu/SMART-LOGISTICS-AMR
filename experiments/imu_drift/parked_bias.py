"""Short, standstill-only attitude diagnostic for an inactive localization session.

Do not reuse this estimate for a journey. The raw gyro, encoder observations,
raw quaternion topic, and the normal driving corrector are unchanged.
"""
from math import isfinite, pi, remainder


class ParkedBias:
    # Never tell correct_imu to zero the observed gyro.
    still = False

    def __init__(self):
        self.fault = None
        self.rows = []
        self.bounds = None
        self.rate = self.start = None

    def require(self, ok, reason):
        if not ok:
            self.fault = reason
            raise ValueError(reason)

    def update(self, ns, angle, positions, velocities, gyro, acceleration):
        self.require(not self.fault, self.fault)
        self.require(type(ns) is int and ns > 0 and len(positions) == len(velocities) == 2
                     and len(gyro) == 3 and all(isfinite(v) for v in
                         (*positions, *velocities, *gyro, angle, acceleration)), 'invalid sample')
        self.require(not any(velocities) and max(map(abs, gyro)) < .03
                     and 9.0 < acceleration < 11.1, 'nonstationary sample')
        if self.bounds is None:
            self.bounds = [(p, p) for p in positions]
        self.bounds = [(min(lo, p), max(hi, p))
                       for (lo, hi), p in zip(self.bounds, positions)]
        self.require(all(hi-lo <= .0032 for lo, hi in self.bounds), 'encoder excursion')
        if self.rows:
            dt = (ns-self.rows[-1][0])*1e-9
            self.require(0 < dt < .18, 'clock or sensor gap')
            change = remainder(angle-self.rows[-1][1], 2*pi)
            self.require(abs(change) < .03*dt + .001, 'yaw jump')
            angle = self.rows[-1][1] + change
        self.rows.append((ns, angle, gyro[2]))
        span = (ns-self.rows[0][0])*1e-9
        self.require(span < 32, 'stationary diagnostic expired')
        if self.rate is None:
            if span < 4:
                return 0.
            self.require(len(self.rows) >= 80, 'insufficient stationary samples')
            times = [(row[0]-self.rows[0][0])*1e-9 for row in self.rows]
            mid = sum(times)/len(times)
            mean = sum(y for _, y, _ in self.rows)/len(times)
            rate = sum((t-mid)*(r[1]-mean) for t, r in zip(times, self.rows))/sum(
                (t-mid)**2 for t in times)
            measured = sum(r[2] for r in self.rows)/len(times)
            self.require(abs(rate) < .02 and abs(rate-measured) < .002, 'gyro disagreement')
            self.require(all(abs(y-mean-rate*(t-mid)) < .002
                             for t, (_, y, _) in zip(times, self.rows)), 'unstable drift')
            self.rate, self.start = rate, (ns, angle)
            print(f'PARKED_FIT rate={rate:.7f} gyro={measured:.7f} n={len(times)}', flush=True)
        # Apply only the single measured rate going forward. Do not snap
        # to zero, continually relearn a yaw rate, or remove later changes.
        correction = -self.rate*(ns-self.start[0])*1e-9
        self.require(abs(angle+correction-self.start[1]) < .02, 'unexpected change after fit')
        return correction


if __name__ == '__main__':
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from .ros_node import connect

    rclpy.init(args=[])
    node = rclpy.create_node('moveit_parked_bias_probe', enable_rosout=False,
                             start_parameter_services=False)
    try:
        connect(node, fail_on_loss=True, parked_probe=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
