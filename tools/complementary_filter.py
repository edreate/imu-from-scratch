#!/usr/bin/env python3
"""Roll and pitch from an accelerometer and a gyroscope.

Two sensors with opposite weaknesses. The accelerometer measures gravity, so it
knows which way is down — correct on average, but jittery, and any real
acceleration adds to gravity and fakes a tilt. The gyroscope measures how fast
the angle is changing, which is smooth and immediate, but it has to be
integrated to become an angle, and integration turns its small bias into an
error that grows without bound.

A complementary filter takes the useful half of each: it integrates the gyro
for the fast changes and lets gravity pull the estimate back by a fraction
`1 - alpha` every step, so the drift never accumulates and the noise never
dominates. The gyro is high-pass filtered and the accelerometer low-pass
filtered — complementary halves of the same signal.

    from complementary_filter import ComplementaryFilter

    filt = ComplementaryFilter(alpha=0.98)
    for t, (ax, ay, az, gx, gy) in samples:
        roll, pitch = filt.update(t, ax, ay, az, gx, gy)

Angles come out in degrees. Accelerations may be in g or m/s² — only the ratio
of the axes matters — but the gyro rates must be degrees per second, because
they are integrated as they arrive. `t` is a monotonic timestamp in seconds;
the filter takes its own step size from the gap between calls, so an uneven
sample rate costs nothing.
"""

from __future__ import annotations

import math

# What the filter consumes. `gz` is absent on purpose: yaw does not tilt the
# gravity vector, so an accelerometer cannot anchor it, and integrating gz on
# its own would only produce a number that quietly drifts away.
INPUTS = ("ax", "ay", "az", "gx", "gy")
OUTPUTS = ("roll_deg", "pitch_deg")


def wrap180(angle: float) -> float:
    """Fold an angle into [-180, 180) so ±180° is one place and not two."""
    return (angle + 180.0) % 360.0 - 180.0


class ComplementaryFilter:
    """Integrate the gyro, anchor to gravity.

    Two limits come with the simplicity. Yaw is missing, for the reason given
    above. And gravity stops distinguishing roll near ±90° of pitch, where the
    axis it would measure roll around is the one it points along.
    """

    def __init__(self, alpha: float = 0.98, settle: float = 1.0):
        self.alpha = alpha
        self.settle = settle  # seconds of stillness used to measure the bias
        self.roll = self.pitch = 0.0
        self.bias = (0.0, 0.0)
        self._sums = [0.0, 0.0]
        self._samples = 0
        self._t0 = self._t = None

    @property
    def calibrating(self) -> bool:
        """True while the opening still-board window is still being averaged."""
        return self._t is not None and self._t - self._t0 < self.settle

    def update(self, t: float, ax: float, ay: float, az: float,
               gx: float, gy: float) -> tuple[float, float]:
        """Fold one sample in and return the estimate (roll, pitch) in degrees."""
        # Where gravity puts "down" in the sensor frame.
        roll_acc = math.degrees(math.atan2(ay, az))
        pitch_acc = math.degrees(math.atan2(-ax, math.hypot(ay, az)))

        if self._t is None:
            # Initial alignment: the first gravity reading is the starting angle,
            # so the estimate opens at the true tilt instead of ramping up to it.
            self._t0 = self._t = t
            self.roll, self.pitch = roll_acc, pitch_acc
            return self.roll, self.pitch

        dt, self._t = t - self._t, t

        if self.calibrating:
            # Hold the board still. A gyro at rest still reports a small rate,
            # and integrating that offset is precisely what makes an estimate
            # drift — so average it now and subtract it from here on.
            self._sums[0] += gx
            self._sums[1] += gy
            self._samples += 1
            self.bias = (self._sums[0] / self._samples, self._sums[1] / self._samples)
            self.roll, self.pitch = roll_acc, pitch_acc
            return self.roll, self.pitch

        # Gyro path: integrate the de-biased rate over the elapsed time.
        roll = self.roll + (gx - self.bias[0]) * dt
        pitch = self.pitch + (gy - self.bias[1]) * dt

        # Fuse. This is alpha*gyro + (1-alpha)*accel, written as a nudge from
        # the gyro estimate toward gravity so the roll term can take the short
        # way round: blending +179° with -179° directly would swing 358°.
        self.roll = wrap180(roll + (1 - self.alpha) * wrap180(roll_acc - roll))
        self.pitch = pitch + (1 - self.alpha) * (pitch_acc - pitch)
        return self.roll, self.pitch
