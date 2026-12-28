"""Anchor EKF: one robot's pose from wheel odometry + delayed scan-to-map fixes. Pure numpy, no ROS
(localizer_node.py wraps it, test/ checks it).

Follows TS-AKF (github longnp54/turtlebot4_gazebo, README §2-3); theory: docs/01_theory.md §5:
  * event driven on the hardware timestamps (dt = t_k - t_{k-1});
  * odometry = control input, Q = dt Q_base + a part per metre driven (~2-3 %, ~0.2 deg/m on the robots);
  * Q_theta adapts to wheel slip from the odometry/gyro yaw-rate gap (§2.8);
  * fix noise R = sigma^2 / c^2 with the scan-to-map confidence c, skipped below c_min (§2.4); NIS (§2.7).
For the real robot:
  * state = anchor a (pose of the odom origin in the map), robot pose p = a (+) o; a fix is fused at its
    scan time with odometry interpolated there (scans arrive 0.1-0.5 s late);
  * the gyro is not a heading measurement (Create 3 odometry already uses it);
  * the published pose follows a (+) o(now) at most rate_xy, rate_th fast, limited in POSE space (a small
    anchor rotation about a far odom origin would move the robot by |o| dtheta).
"""
import math
from bisect import bisect_left
from collections import deque

import numpy as np

CHI2_3_95 = 7.815


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, o):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * o[0] - s * o[1], a[1] + s * o[0] + c * o[1], wrap(a[2] + o[2])])


def anchor_from(p, o):
    """The anchor a with a (+) o = p."""
    th = wrap(p[2] - o[2])
    c, s = math.cos(th), math.sin(th)
    return np.array([p[0] - (c * o[0] - s * o[1]), p[1] - (s * o[0] + c * o[1]), th])


def jac_h(a, o):
    """d (a (+) o) / d a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([[1.0, 0.0, -s * o[0] - c * o[1]],
                     [0.0, 1.0, c * o[0] - s * o[1]],
                     [0.0, 0.0, 1.0]])


class AnchorEKF:
    def __init__(self, q_base_xy=1e-6, q_base_th=6.25e-6, q_xy_m=4e-4, q_th_m=3e-5,
                 slip_window=30, slip_alpha=0.15,
                 sigma_xy=0.05, sigma_th=math.radians(1.5), c_min=0.3, gate=11.34,
                 rate_xy=0.02, rate_th=math.radians(0.5), history=3.0):
        self.q_base = (q_base_xy, q_base_th)       # per second (README Q_base)
        self.q_m = (q_xy_m, q_th_m)                # per metre driven
        self.q_th_nom = q_base_th
        self.q_th = q_base_th                      # adapted (README §2.8)
        self.slip = deque(maxlen=slip_window)
        self.slip_alpha = slip_alpha
        self.sigma = (sigma_xy, sigma_th)
        self.c_min, self.gate = c_min, gate
        self.rate = (rate_xy, rate_th)
        self.history = history
        self.hist = deque()                        # (t, o) odom poses, oldest first
        self.a = self.P = None                     # anchor estimate, covariance
        self.a_out = self.t_out = None             # rate-limited anchor used for the output
        self.accepted = self.rejected = self.skipped = 0
        self.nis = float('nan')
        self.nis_in = self.nis_n = 0

    @property
    def ready(self):
        return self.a is not None

    # ---------------------------------------------------------------- inputs
    def gyro_gap(self, omega_odom, omega_imu):
        """README §2.8: Q_theta <- (1-alpha) Q_theta + alpha max(mean(dw^2), Q_theta_nom)."""
        self.slip.append((omega_odom - omega_imu) ** 2)
        if len(self.slip) == self.slip.maxlen:
            target = max(float(np.mean(self.slip)), self.q_th_nom)
            self.q_th = (1.0 - self.slip_alpha) * self.q_th + self.slip_alpha * target

    def odom(self, t, o):
        o = np.asarray(o, float)
        if self.hist and t <= self.hist[-1][0]:
            return
        if self.hist and self.ready:
            t0, o0 = self.hist[-1]
            dt = t - t0
            ds, dth = math.hypot(o[0] - o0[0], o[1] - o0[1]), abs(wrap(o[2] - o0[2]))
            qx = self.q_base[0] * dt + self.q_m[0] * ds
            qt = self.q_th * dt + self.q_m[1] * ds + self.q_m[1] * dth
            G = self._g(o)
            self.P = self.P + G @ np.diag([qx, qx, qt]) @ G.T
        self.hist.append((t, o))
        while self.hist and self.hist[0][0] < t - self.history:
            self.hist.popleft()
        self._advance_output(t)

    def measure(self, t_z, z, confidence=1.0):
        """Fuse an absolute pose z = (x, y, theta) of scan time t_z. Returns True if used."""
        if confidence < self.c_min:
            self.skipped += 1
            return False
        o = self.odom_at(t_z)
        if o is None:
            self.skipped += 1
            return False
        z = np.asarray(z, float)
        R = self._r(confidence)
        if not self.ready:                          # first fix: start from it
            self.a = anchor_from(z, o)
            G = self._g(o)
            self.P = G @ R @ G.T
            self.a_out, self.t_out = self.a.copy(), self.hist[-1][0]
            self.accepted += 1
            return True
        nu = z - compose(self.a, o)
        nu[2] = wrap(nu[2])
        H = jac_h(self.a, o)
        S = H @ self.P @ H.T + R
        Si = np.linalg.inv(S)
        self.nis = float(nu @ Si @ nu)
        self.nis_n += 1
        self.nis_in += self.nis <= CHI2_3_95
        if self.nis > self.gate:
            self.rejected += 1
            return False
        K = self.P @ H.T @ Si
        self.a = self.a + K @ nu
        self.a[2] = wrap(self.a[2])
        IKH = np.eye(3) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T          # Joseph form
        self.accepted += 1
        return True

    # ---------------------------------------------------------------- outputs
    def pose(self):
        """Rate-limited fused pose at the latest odom sample (None before the first fix)."""
        if not self.ready or not self.hist:
            return None
        return compose(self.a_out, self.hist[-1][1])

    def pose_unlimited(self):
        if not self.ready or not self.hist:
            return None
        return compose(self.a, self.hist[-1][1])

    def pose_cov(self):
        """Covariance of the (unlimited) pose at the latest odom sample."""
        H = jac_h(self.a, self.hist[-1][1])
        return H @ self.P @ H.T

    def nis_share(self):
        return self.nis_in / self.nis_n if self.nis_n else float('nan')

    def odom_at(self, t):
        if not self.hist:
            return None
        if t >= self.hist[-1][0]:
            return self.hist[-1][1] if t - self.hist[-1][0] < 0.25 else None
        if t < self.hist[0][0]:
            return None
        i = bisect_left(self.hist, t, key=lambda h: h[0])
        (t0, o0), (t1, o1) = self.hist[i - 1], self.hist[i]
        w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return np.array([o0[0] + w * (o1[0] - o0[0]), o0[1] + w * (o1[1] - o0[1]),
                         wrap(o0[2] + w * wrap(o1[2] - o0[2]))])

    # ---------------------------------------------------------------- internals
    def _g(self, o):
        """d a / d p at fixed o: maps noise added at the robot (pose space) to the anchor."""
        th = self.a[2] if self.a is not None else 0.0
        c, s = math.cos(th), math.sin(th)
        ro = (c * o[0] - s * o[1], s * o[0] + c * o[1])
        return np.array([[1.0, 0.0, ro[1]],
                         [0.0, 1.0, -ro[0]],
                         [0.0, 0.0, 1.0]])

    def _r(self, c):
        sx, st = self.sigma
        return np.diag([sx ** 2, sx ** 2, st ** 2]) / max(c, 1e-3) ** 2

    def _advance_output(self, t):
        if not self.ready:
            return
        dt = max(0.0, t - self.t_out)
        self.t_out = t
        o = self.hist[-1][1]
        cur, tgt = compose(self.a_out, o), compose(self.a, o)
        d = tgt - cur
        d[2] = wrap(d[2])
        n, lim = math.hypot(d[0], d[1]), self.rate[0] * dt
        if n > lim:
            d[:2] *= lim / n
        d[2] = max(-self.rate[1] * dt, min(self.rate[1] * dt, d[2]))
        self.a_out = anchor_from(cur + d, o)
