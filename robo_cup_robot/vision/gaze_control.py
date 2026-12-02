"""Yaw-only gaze control: turn in place to look at a guest without wobbling.

Same ideas as the Help Me Carry follower (task2_follow/person_follow_node.py),
applied to turning only:

* Hysteresis ("comfort zone"): start turning only when the guest is more than
  ``start`` off straight ahead, then turn until within ``stop`` and hold. A
  single tight deadband plus a minimum wheel speed overshoots and turns back.
* Kalman filter on the guest's direction in the world frame (robot heading +
  camera bearing), so the robot's own turning does not look like guest motion
  and single-frame detection jitter is smoothed out.
* Turn speed proportional to the remaining error, never below what the wheels
  need to move.
"""

import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class HeadingKalman:
    """Constant-rate Kalman filter on one angle (state: angle, angular rate)."""

    def __init__(self, accel_noise=1.0, meas_noise=0.05):
        self.accel_noise = accel_noise  # rad/s^2: how fast the guest's direction may change
        self.meas_noise = meas_noise    # rad: camera bearing noise
        self.x = None
        self.P = None
        self.t = None

    def reset(self, z, t):
        self.x = [z, 0.0]
        self.P = [[self.meas_noise ** 2, 0.0], [0.0, 1.0]]
        self.t = t

    def predict(self, t):
        if self.x is None or t <= self.t:
            return
        dt = t - self.t
        q = self.accel_noise ** 2
        a, r = self.x
        (p00, p01), (p10, p11) = self.P
        self.x = [wrap(a + r * dt), r]
        self.P = [
            [p00 + dt * (p10 + p01) + dt * dt * p11 + q * dt ** 4 / 4, p01 + dt * p11 + q * dt ** 3 / 2],
            [p10 + dt * p11 + q * dt ** 3 / 2, p11 + q * dt * dt],
        ]
        self.t = t

    def update(self, z, t):
        if self.x is None or t - self.t > 1.0:
            self.reset(z, t)
            return
        self.predict(t)
        innovation = wrap(z - self.x[0])
        if abs(innovation) > math.radians(40):  # a different person/track: restart
            self.reset(z, t)
            return
        (p00, p01), (p10, p11) = self.P
        s = p00 + self.meas_noise ** 2
        k0, k1 = p00 / s, p10 / s
        self.x = [wrap(self.x[0] + k0 * innovation), self.x[1] + k1 * innovation]
        self.P = [[(1 - k0) * p00, (1 - k0) * p01], [p10 - k1 * p00, p11 - k1 * p01]]

    @property
    def angle(self):
        return None if self.x is None else self.x[0]


class GazeController:
    """Decide the turn speed (rad/s, + = left) from robot heading and guest bearing."""

    def __init__(self, start_deg=8.0, stop_deg=3.0, gain=1.2, min_speed=0.30, max_speed=0.6,
                 coast_s=0.5, accel_noise=1.0, meas_noise=0.05, lead_s=0.3,
                 lag_s=0.35, moving_rate=0.15):
        self.start = math.radians(start_deg)
        self.stop = math.radians(stop_deg)
        self.gain, self.min_speed, self.max_speed = gain, min_speed, max_speed
        self.coast_s = coast_s
        self.lead_s = lead_s  # aim where the guest will be (like the follower's lead_time)
        # Camera + motor lag: the robot keeps turning ~lag_s after each command, so
        # judge the error that will remain after that (prevents overshoot wobble).
        self.lag_s = lag_s
        self.moving_rate = moving_rate  # rad/s: only lead a guest clearly moving
        self.last_speed = 0.0
        self.filter = HeadingKalman(accel_noise, meas_noise)
        self.turning = False
        self.last_measurement = None

    def update(self, t, bearing=None, robot_yaw=None):
        """bearing: guest angle in the image (rad, + = camera right) or None if not seen.

        robot_yaw: robot heading from odometry (rad) or None. Returns (speed, error)
        where error is how far (rad, + = left) the robot still has to turn.
        """
        yaw = 0.0 if robot_yaw is None else robot_yaw
        if bearing is not None:
            # Image-right is negative robot yaw; track the guest's direction in the world.
            self.filter.update(wrap(yaw - bearing), t)
            self.last_measurement = t
        elif self.last_measurement is None or t - self.last_measurement > self.coast_s:
            self.turning = False
            self.last_speed = 0.0
            return 0.0, None
        else:
            self.filter.predict(t)
        if robot_yaw is None and bearing is not None:
            error = -bearing  # no odometry: act on the raw bearing (hysteresis still applies)
        else:
            rate = self.filter.x[1] if self.filter.x is not None else 0.0
            lead = rate * self.lead_s if abs(rate) > self.moving_rate else 0.0
            error = wrap(self.filter.angle + lead - yaw)
        error -= self.last_speed * self.lag_s  # what is left after the turn already under way
        if not self.turning and abs(error) > self.start:
            self.turning = True
        elif self.turning and abs(error) < self.stop:
            self.turning = False
        if not self.turning:
            self.last_speed = 0.0
            return 0.0, error
        speed = math.copysign(max(self.min_speed, min(self.max_speed, self.gain * abs(error))), error)
        self.last_speed = speed
        return speed, error
