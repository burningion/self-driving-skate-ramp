"""
Keeping the ramp on the sidewalk's centre line: the estimate of where it is,
and the decision to tap the steering left or right.

Nothing here talks to hardware. steering_replay.py runs it against recorded
runs and in simulation; the control loop can call the same two classes live.

    est, ctl = Estimator(p), Controller(p)
    every control tick (50 Hz):
        est.predict(dt, erpm, steer_sent_last_tick)
        est.gyro(yaw_rate)                          # rad/s, + = turning right
        est.vision(offset_m, heading_rad, edges)    # when a picture has been processed
        steer = ctl.step(est, dt)                   # -1 left, 0, +1 right

Signs, everywhere: offset + = right of the centre line (facing forwards),
heading + = turned clockwise seen from above, steer angle + = steering right,
speed + = forwards (the RealSense end leading).

The model behind it (L = axle to axle, v = speed, the camera over the front axle,
the front truck steered):
    steer angle    changes at steer_rate while the actuator is tapped
    heading        changes at v * steer / L
    offset         changes at v * (heading + steer)     (the front axle goes where its wheels point)
"""
from dataclasses import asdict, dataclass

import numpy as np

DEG = np.pi / 180


@dataclass
class Params:
    # the ramp, measured
    wheelbase_m: float = 0.84           # axle to axle (33")
    # the ramp, fitted from runs by steering_replay.py
    m_per_erpm: float = 3.9e-4          # speed in m/s per unit of VESC ERPM
    steer_rate: float = 0.15            # rad of steer angle per second of tapping
    tap_dead_s: float = 0.0             # start of each tap during which nothing moves yet
    steer_lag_s: float = 0.0            # 1st-order lag (s) as a top-heavy ramp leans into a tap (0 = instant)

    # controller
    settle_m: float = 2.0               # distance scale of the correction: smaller = sharper
    damping: float = 1.0
    max_heading: float = 10 * DEG       # never aim more than this across the sidewalk
    max_steer: float = 8 * DEG
    deadband: float = 1.0 * DEG         # steer error not worth a tap
    min_tap_s: float = 0.06
    max_tap_s: float = 0.4
    tap_fraction: float = 0.8           # each tap aims to close this much of the steer error
    min_pause_s: float = 0.15           # between taps, for the turn to show in the gyro
    min_speed: float = 0.3              # m/s; below this, leave the steering alone
    roll_inhibit: float = 0.0           # rad/s of roll rate into the tap direction above which we wait (0 = off)

    # estimator: how much to trust what
    vision_offset_sd: float = 0.03      # m, with both edges seen
    vision_heading_sd: float = 1.5 * DEG
    one_edge_factor: float = 1.5        # one edge seen: this much less trusted
    gyro_sd: float = 0.06               # rad/s per control tick, driving (bumps included)
    drift_offset: float = 0.02          # per sqrt(second): how fast the truth wanders off the model
    drift_heading: float = 2.0 * DEG
    drift_steer: float = 1.0 * DEG
    tap_rate_error: float = 0.4         # the actuator's speed is only known this well (fraction)
    gate: float = 4.0                   # vision further than this many sd from the estimate is thrown out...
    gate_agree: int = 3                 # ...unless this many pictures in a row say the same thing
    max_offset: float = 1.0             # m; vision claiming more than this is never believed
    blind_s: float = 8.0                # this long without a usable picture and the estimate is no longer trusted:
                                        # steer straight until gate_agree pictures in a row agree again.
                                        # (Crossing a driveway is about 5 s with no edges in view.)

    def to_json(self):
        return asdict(self)


def ramp_params(base=None):
    """Top-heavy defaults derived from a no-ramp Params, for when steering_model_ramp.json isn't fitted yet."""
    p = Params(**(base.to_json() if base is not None else {}))
    p.steer_rate = max(p.steer_rate, 15.0 * DEG)    # lean-to-steer of the rear truck amplifies actuator taps
    p.tap_dead_s = max(p.tap_dead_s, 0.02)          # short-tap dead time fitted on tightened-truck ramp runs
    p.steer_lag_s = 0.18                            # heavy ramp takes ~0.15-0.25 s to finish leaning into a tap
    p.settle_m = 2.3                                # gentler arcs so we don't excite the roll mode, without a huge dead zone
    p.damping = 1.1
    p.max_heading = 8 * DEG
    p.max_steer = 6 * DEG
    p.deadband = 1.0 * DEG
    p.tap_fraction = 0.75
    p.min_pause_s = 0.25
    p.max_tap_s = 0.25
    p.drift_steer = 2.0 * DEG                       # faster gyro tracking when uncommanded lean-steer occurs
    p.roll_inhibit = 4.0 * DEG                      # hold off tapping further while already rolling that way
    return p


class RollTracker:
    """
    Tracks dynamic roll relative to the sidewalk's slowly varying cross-slope.

    RealSense D455 axes: x right, y down, z forward.
      roll_left (+ = left side down, horizon slopes down-to-right in the picture):
          d(roll_left)/dt = -gyro_z
          accel_x = v * yaw_rate + g * sin(roll_left),  accel_y = -g * cos(roll_left)

    Fusing gyro_z with centripetal-corrected accel (tau_comp) tracks roll cleanly
    through bumps and turns; subtracting a slower baseline (tau_base) removes the
    sidewalk's own cross-slope while keeping every dynamic lean/rocking swing.
    """

    def __init__(self, tau_comp=1.5, tau_base=10.0, max_comp=12 * DEG):
        self.tau_comp = tau_comp
        self.tau_base = tau_base
        self.max_comp = max_comp
        self.roll_tot = 0.0             # rad, + = rolled left (gravity-referenced)
        self.roll_base = 0.0            # rad, slow baseline (tracks sidewalk cross-slope)
        self.roll_dyn = 0.0             # rad, + = rolled left relative to baseline (passed to vision)
        self.roll_rate = 0.0            # rad/s, + = rolling right (smoothed gyro_z)
        self.gz_bias = 0.0
        self._bias_n = 0
        self._init = False

    def update(self, dt, v, yaw_rate, roll_rate, ax=None, ay=None):
        """Advance by dt seconds. yaw_rate = gyro_y, roll_rate = gyro_z (rad/s), ax/ay in m/s2."""
        if abs(v) < 0.02:
            if abs(roll_rate - self.gz_bias) < 0.05 or self._bias_n == 0:
                self._bias_n = min(self._bias_n + 1, 200)
                self.gz_bias += (roll_rate - self.gz_bias) / self._bias_n
        gz = roll_rate - self.gz_bias   # + = rolling right, - = rolling left
        a_r = dt / (0.08 + dt)
        self.roll_rate += a_r * (gz - self.roll_rate)

        has_acc = ax is not None and ay is not None and np.isfinite(ax) and np.isfinite(ay) and ay < -3.0
        if has_acc:
            r_acc = float(np.arctan2(ax - v * yaw_rate, -ay))
            if not self._init:
                self.roll_tot = self.roll_base = r_acc
                self._init = True
            else:
                r_acc = float(np.clip(r_acc, self.roll_tot - 0.35, self.roll_tot + 0.35))
                a_c = dt / (self.tau_comp + dt)
                self.roll_tot = (1.0 - a_c) * (self.roll_tot - gz * dt) + a_c * r_acc
        else:
            self.roll_tot -= gz * dt
            self._init = True

        # During hard turns, slow baseline adaptation so sustained lean isn't treated as cross-slope.
        tau_b = self.tau_base * 3.0 if abs(yaw_rate) > 0.12 else self.tau_base
        a_b = dt / (tau_b + dt)
        self.roll_base += a_b * (self.roll_tot - self.roll_base)
        self.roll_dyn = float(np.clip(self.roll_tot - self.roll_base, -self.max_comp, self.max_comp))
        return self.roll_dyn


class Estimator:
    """Offset, heading and steer angle (self.x), with how sure it is (self.P).
    When steer_lag_s > 0, internally tracks a 4th state: steer_eq (the equilibrium
    steer angle the actuator has commanded, which actual steer relaxes toward)."""

    def __init__(self, p):
        self.p = p
        self._x = np.zeros(4)
        self._P = np.diag([0.5 ** 2, (20 * DEG) ** 2, (10 * DEG) ** 2, (10 * DEG) ** 2])
        self.v = 0.0
        self.gyro_bias = 0.0
        self._bias_n = 0
        self.roll_rate = 0.0            # rad/s, + = rolling right (for roll_inhibit)
        self._tap = 0.0                 # how long the current tap has lasted
        self._thrown = []               # the pictures thrown out in a row, while they agree with each other
        self._t_vision = 0.0            # time since the last vision update that was used
        self.sure = False               # the offset and heading are backed by pictures that agreed with each other
        self.last = {}                  # last innovations, for looking at afterwards

    @property
    def x(self):
        return self._x[:3]

    @x.setter
    def x(self, val):
        self._x[:3] = val
        if self.p.steer_lag_s <= 0:
            self._x[3] = self._x[2]

    @property
    def P(self):
        return self._P[:3, :3]

    @P.setter
    def P(self, val):
        self._P[:3, :3] = val

    @property
    def steer_eq(self):
        """Equilibrium steer angle the actuator is aiming for (equals x[2] when steer_lag_s == 0)."""
        return float(self._x[3] if self.p.steer_lag_s > 0 else self._x[2])

    def roll(self, roll_rate):
        """Roll rate in rad/s (+ = rolling right), smoothed by RollTracker or raw gyro_z."""
        self.roll_rate = float(roll_rate)

    def predict(self, dt, erpm, steer):
        """Advance by one tick. steer is what was sent to the actuator over that tick (-1, 0, 1)."""
        p = self.p
        v = self.v = p.m_per_erpm * erpm
        self._tap = self._tap + dt if steer else 0.0
        moving = steer if self._tap > p.tap_dead_s else 0
        lag = p.steer_lag_s
        F = np.eye(4)
        F[0, 1] = F[0, 2] = v * dt
        F[1, 2] = v * dt / p.wheelbase_m
        s = min(abs(v), 1.0)            # standing still, nothing drifts but the actuator
        tap_q = (p.tap_rate_error * p.steer_rate) ** 2 * 0.15 * dt * abs(steer)    # about right after a usual 0.15 s tap
        if lag > 0:
            a = min(1.0, dt / lag)
            F[2, 2], F[2, 3] = 1.0 - a, a
            self._x = F @ self._x
            self._x[3] += p.steer_rate * moving * dt
            q = np.array([p.drift_offset * s, p.drift_heading * s, p.drift_steer * s, p.drift_steer * s]) ** 2 * dt
            q[3] += tap_q
            self._P = F @ self._P @ F.T + np.diag(q)
        else:
            F3 = F[:3, :3]
            self._x[:3] = F3 @ self._x[:3]
            self._x[2] += p.steer_rate * moving * dt
            self._x[3] = self._x[2]
            q3 = np.array([p.drift_offset * s, p.drift_heading * s, p.drift_steer * s]) ** 2 * dt
            q3[2] += tap_q
            self._P[:3, :3] = F3 @ self._P[:3, :3] @ F3.T + np.diag(q3)
            self._P[3, :] = self._P[2, :]
            self._P[:, 3] = self._P[:, 2]
        self._t_vision += dt
        if self._t_vision > p.blind_s:
            self.sure = False
        for z in self._thrown:          # carry the thrown-out pictures along with the ramp's own motion
            z[0] += v * (z[1] + self._x[2]) * dt
            z[1] += v * self._x[2] / p.wheelbase_m * dt

    def _update(self, z, H, R):
        if self.p.steer_lag_s > 0:
            S = H @ self._P @ H.T + R
            K = self._P @ H.T @ np.linalg.inv(S)
            self._x = self._x + K @ (z - H @ self._x)
            self._P = (np.eye(4) - K @ H) @ self._P
        else:
            H3 = H[:, :3]
            S = H3 @ self._P[:3, :3] @ H3.T + R
            K = self._P[:3, :3] @ H3.T @ np.linalg.inv(S)
            self._x[:3] = self._x[:3] + K @ (z - H3 @ self._x[:3])
            self._x[3] = self._x[2]
            self._P[:3, :3] = (np.eye(3) - K @ H3) @ self._P[:3, :3]

    def gyro(self, yaw_rate):
        """Yaw rate in rad/s (+ = turning right). Driving, it shows the steer angle; standing, the gyro's own offset."""
        p = self.p
        if abs(self.v) < 0.02:
            if abs(yaw_rate - self.gyro_bias) < 0.05 or self._bias_n == 0:
                self._bias_n = min(self._bias_n + 1, 200)
                self.gyro_bias += (yaw_rate - self.gyro_bias) / self._bias_n
            return
        if abs(self.v) < p.min_speed:
            return
        H = np.array([[0.0, 0.0, self.v / p.wheelbase_m, 0.0]])
        z = np.array([yaw_rate - self.gyro_bias])
        self.last["gyro"] = float(z[0] - (H @ self._x)[0])
        self._update(z, H, np.array([[p.gyro_sd ** 2]]))

    def vision(self, offset_m, heading_rad, edges=2):
        """One processed picture. Returns False if it was thrown out as not believable."""
        p = self.p
        if not edges or not np.isfinite(offset_m) or not np.isfinite(heading_rad) or abs(offset_m) > p.max_offset:
            return False
        k = 1.0 if edges >= 2 else p.one_edge_factor
        H = np.eye(4)[:2]
        R = np.diag([(p.vision_offset_sd * k) ** 2, (p.vision_heading_sd * k) ** 2])
        z = np.array([offset_m, heading_rad])
        d = z - H @ self._x
        S = H @ self._P @ H.T + R
        far = float(d @ np.linalg.inv(S) @ d) > p.gate ** 2
        self.last["vision"] = (float(d[0]), float(d[1]), far)
        if far or not self.sure:        # not sure: one picture alone is never taken at its word
            if self._thrown and (abs(z[0] - self._thrown[-1][0]) > 0.10 or abs(z[1] - self._thrown[-1][1]) > 4 * DEG):
                self._thrown = []       # it does not even agree with the last one thrown out
            self._thrown.append(z.copy())
            if len(self._thrown) < p.gate_agree:
                return False
            # vision has insisted, consistently: it is the estimate that is lost
            self._P[:2, :2] += np.diag([0.5 ** 2, (20 * DEG) ** 2])
            self.sure = True
        self._thrown = []
        self._t_vision = 0.0
        self._update(z, H, R)
        return True

    @property
    def blind_s(self):
        """How long since a picture was last used."""
        return self._t_vision


class Controller:
    """Decides the tap. Call step() every control tick."""

    def __init__(self, p):
        self.p = p
        self.out = 0
        self._since = 1e9               # how long the output has been what it is
        self._length = 0.0              # how long the current tap is meant to last

    def target(self, x, v):
        """The steer angle that brings the leading axle back to the centre line."""
        p = self.p
        L = p.wheelbase_m
        d = 1.0 if v >= 0 else -1.0
        offset, heading, _ = x
        lead = offset if d > 0 else offset - L * heading    # the camera is over the front axle
        along = d * heading                                 # heading, as seen in the direction of travel
        k_heading = 2 * p.damping / p.settle_m
        aim = np.clip(-lead / (2 * p.damping * p.settle_m), -p.max_heading, p.max_heading)
        return float(np.clip(-L * k_heading * (along - aim), -p.max_steer, p.max_steer))

    def aim(self, est):
        """The steer angle to go for now: towards the centre line, or straight ahead while the estimate isn't sure."""
        return self.target(est.x, est.v) if est.sure else 0.0

    def want(self, est):
        """-1, 0 or +1: which way the steer angle is off by more than the deadband (no tap timing)."""
        if abs(est.v) < self.p.min_speed:
            return 0
        err = self.aim(est) - est.steer_eq
        return int(np.sign(err)) if abs(err) > self.p.deadband else 0

    def step(self, est, dt):
        p = self.p
        self._since += dt
        if abs(est.v) < p.min_speed:
            new = 0
        else:
            err = self.aim(est) - est.steer_eq
            if self.out == 0:
                new = int(np.sign(err)) if abs(err) > p.deadband and self._since >= p.min_pause_s else 0
                if new and p.roll_inhibit > 0 and new * est.roll_rate > p.roll_inhibit:
                    new = 0             # already rolling into this turn: wait for the lean to settle
                # the length is set at the start from the known actuator speed, not by watching the
                # estimate cross the target: the estimate trails the actuator, so that would overshoot
                self._length = float(np.clip(p.tap_fraction * abs(err) / p.steer_rate + p.tap_dead_s, p.min_tap_s, p.max_tap_s))
            else:
                new = self.out if self._since < self._length - 1e-9 else 0
        if new != self.out:
            self.out, self._since = new, 0.0
        return self.out
