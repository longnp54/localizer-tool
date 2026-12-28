import math

import numpy as np

from tb4_localizer.anchor_ekf import AnchorEKF, anchor_from, compose, jac_h, wrap


def test_compose_inverse():
    a, o = np.array([1.0, -2.0, 0.7]), np.array([10.0, 3.0, -2.5])
    p = compose(a, o)
    assert np.allclose(anchor_from(p, o), a)


def test_jacobian_numeric():
    a, o = np.array([-9.5, 0.5, -1.69]), np.array([-0.2, 10.0, 1.74])
    H, e = jac_h(a, o), 1e-6
    for j in range(3):
        d = np.zeros(3)
        d[j] = e
        num = (compose(a + d, o) - compose(a - d, o)) / (2 * e)
        num[2] = wrap(num[2] * 2 * e) / (2 * e)
        assert np.allclose(H[:, j], num, atol=1e-6)


def drive(ekf, truth_anchor, scale=1.0, yaw_rate_err=0.0, meas_every=10, delay=0.3, noise=0.0,
          steps=1800, v=0.1, rng=None):
    """Robot drives straight at v (20 Hz); odom over-counts by `scale` and drifts in yaw."""
    rng = rng or np.random.default_rng(0)
    p = compose(truth_anchor, np.zeros(3))          # true pose
    o = np.zeros(3)                                  # odom pose
    pending, max_step, prev = [], 0.0, None
    for k in range(steps):
        t = k * 0.05
        p = p + np.array([v * 0.05 * math.cos(p[2]), v * 0.05 * math.sin(p[2]), 0.0])
        o = o + np.array([scale * v * 0.05 * math.cos(o[2]), scale * v * 0.05 * math.sin(o[2]),
                          yaw_rate_err * 0.05])
        ekf.odom(t, o)
        if k % meas_every == 0:
            pending.append((t, p + rng.normal(0, noise, 3) * [1, 1, 0.02]))
        while pending and pending[0][0] <= t - delay:
            tz, z = pending.pop(0)
            ekf.measure(tz, z)
        q = ekf.pose()
        if q is not None and prev is not None:
            max_step = max(max_step, math.hypot(*(q - prev)[:2]))
        prev = q
    return p, ekf, max_step


def test_static_converges():
    ekf = AnchorEKF()
    a = np.array([2.0, 1.0, 0.5])
    p, ekf, _ = drive(ekf, a, v=0.0, noise=0.05, steps=600)
    assert np.linalg.norm(ekf.pose_unlimited()[:2] - p[:2]) < 0.03


def test_drift_is_corrected_and_rate_bounded():
    # 3 % scale error + 2 deg/min heading drift over 9 m (the real robot1/robot3 case)
    ekf = AnchorEKF()
    a = np.array([0.4, -0.4, 0.0])
    p, ekf, step = drive(ekf, a, scale=1.03, yaw_rate_err=math.radians(2.0) / 60, noise=0.03,
                         steps=1800, v=0.1)
    odom_only = compose(a, np.array([1.03 * 0.1 * 90, 0, 0]))      # ~27 cm long
    assert np.linalg.norm(odom_only[:2] - p[:2]) > 0.2
    assert np.linalg.norm(ekf.pose()[:2] - p[:2]) < 0.05
    assert step <= 0.1 * 0.05 * 1.03 + 0.02 * 0.05 + 1e-9     # odom motion + rate limit per tick


def test_delay_uses_odom_at_scan_time():
    # perfect odom, 0.5 s delayed exact fixes: the estimate must not lag the motion
    ekf = AnchorEKF()
    a = np.array([1.0, 2.0, 0.3])
    p, ekf, _ = drive(ekf, a, delay=0.5, v=0.3, steps=400)
    assert np.linalg.norm(ekf.pose()[:2] - p[:2]) < 0.005


def test_outlier_rejected():
    ekf = AnchorEKF()
    ekf.odom(0.0, [0, 0, 0])
    assert ekf.measure(0.0, [1.0, 1.0, 0.0])
    for k in range(1, 20):
        ekf.odom(0.05 * k, [0, 0, 0])
    assert not ekf.measure(0.9, [2.0, 1.0, 0.0])          # 1 m jump, robot still
    assert np.allclose(ekf.pose_unlimited(), [1.0, 1.0, 0.0])
    assert not ekf.measure(0.9, [1.0, 1.0, 0.0], confidence=0.2)     # below c_min: skipped
    assert ekf.skipped == 1


def test_slip_raises_heading_noise():
    ekf = AnchorEKF(slip_window=5)
    q0 = ekf.q_th
    for _ in range(20):
        ekf.gyro_gap(0.3, 0.0)                          # 0.3 rad/s encoder-gyro gap = slipping
    assert ekf.q_th > 10 * q0
    for _ in range(200):
        ekf.gyro_gap(0.0, 0.0)                          # grip back: returns to nominal
    assert abs(ekf.q_th - ekf.q_th_nom) < 1e-3 * q0 + 1e-12


def test_low_confidence_weighs_less():
    a, b = AnchorEKF(), AnchorEKF()
    for e in (a, b):
        e.odom(0.0, [0, 0, 0])
        e.measure(0.0, [0.0, 0.0, 0.0])
        e.odom(0.05, [0, 0, 0])
    a.measure(0.05, [0.05, 0.0, 0.0], confidence=1.0)
    b.measure(0.05, [0.05, 0.0, 0.0], confidence=0.5)
    assert a.pose_unlimited()[0] > b.pose_unlimited()[0] > 0
