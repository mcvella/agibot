"""A simulated X2-like robot for the lidar-inertial odometry tests (from the DLIO port's synthetic test).

A box room with pillars is ray-cast by a lidar riding a known smooth trajectory (still for
4 s so the IMU calibrates, then moving and turning), with a synthetic IMU (gyro and specific
force, with bias and noise).
"""

import numpy as np

G = 9.80665
ROOM_MIN = np.array([-7.0, -5.0, 0.0])
ROOM_MAX = np.array([7.0, 5.0, 3.2])
# Pillars / furniture (axis-aligned boxes) so every direction is constrained.
BOXES = [
    ((-3.0, 2.6, 0.0), (-2.4, 3.2, 3.2)),
    ((2.0, -3.1, 0.0), (2.5, -2.6, 3.2)),
    ((4.0, 2.0, 0.0), (5.5, 3.0, 0.9)),
    ((-5.0, -3.5, 0.0), (-4.0, -2.0, 1.4)),
    ((0.5, 3.2, 0.0), (1.0, 3.7, 2.0)),
    ((-1.5, -4.0, 0.0), (-0.5, -3.4, 1.1)),
]


def _wall_clutter(seed=7, n=40):
    """Shelves/cabinets along the walls: a narrow-view lidar facing one wall still
    sees structure along it (a bare wall leaves translation along it free)."""
    rng = np.random.default_rng(seed)
    boxes = []
    for _ in range(n):
        wall = rng.integers(4)
        w, dpt, h = rng.uniform(0.3, 1.5), rng.uniform(0.15, 0.9), rng.uniform(0.3, 2.6)
        z0 = 0.0 if rng.random() < 0.7 else rng.uniform(0.8, 1.8)
        if wall < 2:  # x walls
            x0 = ROOM_MIN[0] if wall == 0 else ROOM_MAX[0] - dpt
            y0 = rng.uniform(ROOM_MIN[1], ROOM_MAX[1] - w)
            boxes.append(((x0, y0, z0), (x0 + dpt, y0 + w, min(z0 + h, ROOM_MAX[2]))))
        else:  # y walls
            y0 = ROOM_MIN[1] if wall == 2 else ROOM_MAX[1] - dpt
            x0 = rng.uniform(ROOM_MIN[0], ROOM_MAX[0] - w)
            boxes.append(((x0, y0, z0), (x0 + w, y0 + dpt, min(z0 + h, ROOM_MAX[2]))))
    return boxes


BOXES += _wall_clutter()


def rot(yaw, pitch, roll):
    cz, sz, cy, sy, cx, sx = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    return Rz @ Ry @ Rx


def ramp(t):
    """Smooth 0 -> t time warp: zero until 4 s, C2-smooth start."""
    s = np.clip(t - 4.0, 0, None)
    w = np.where(s < 2.0, s**3 / 4.0 - s**4 / 16.0, s - 1.0)  # value/slope/curvature continuous
    return w


def truth(t):
    """Base pose at times t: position (n,3), rotation (n,3,3)."""
    t = np.atleast_1d(t)
    tau = ramp(t)
    x = 3.0 * np.sin(0.22 * tau)
    y = 2.0 * np.sin(0.15 * tau) * np.cos(0.05 * tau)
    z = 0.03 * np.sin(1.7 * tau)
    yaw = 0.9 * np.sin(0.25 * tau) + 0.15 * tau
    pitch = 0.04 * np.sin(1.1 * tau)
    roll = 0.03 * np.sin(1.3 * tau + 0.5)
    P = np.stack([x, y, z], 1)
    R = np.stack([rot(a, b, c) for a, b, c in zip(yaw, pitch, roll)])
    return P, R


def raycast(o, d):
    """Distance along unit rays d (n,3) from origins o (n,3) to the first surface."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (ROOM_MIN - o) * inv
        t2 = (ROOM_MAX - o) * inv
        tfar = np.where(d > 0, t2, t1)
        tfar = np.where(np.isfinite(tfar), tfar, np.inf)
        best = tfar.min(1)
        for lo, hi in BOXES:
            lo, hi = np.array(lo), np.array(hi)
            a = (lo - o) * inv
            b = (hi - o) * inv
            tn = np.nanmax(np.minimum(a, b), 1)
            tf = np.nanmin(np.maximum(a, b), 1)
            hit = (tn <= tf) & (tn > 0)
            best = np.where(hit & (tn < best), tn, best)
    return best


def imu_samples(rate, T_bi, t_end, rng, gyro_bias, accel_bias, noise=True):
    ts = np.arange(0.0, t_end, 1.0 / rate) + 0.0013
    h = 1e-3
    R_bi, t_bi = T_bi[:3, :3], T_bi[:3, 3]
    out = []
    for t in ts:
        P, R = truth(np.array([t - h, t, t + h]))
        # body angular velocity from R(t-h)^T R(t+h)
        dR = R[0].T @ R[2]
        ang = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2.0
        w_b = ang / (2 * h)
        p_imu = P + np.einsum("nij,j->ni", R, t_bi)
        a_w = (p_imu[2] - 2 * p_imu[1] + p_imu[0]) / h**2
        R_imu = R[1] @ R_bi
        f = R_imu.T @ (a_w + np.array([0, 0, G]))
        w = R_bi.T @ w_b
        if noise:
            w = w + gyro_bias + rng.normal(0, 0.003, 3)
            f = f + accel_bias + rng.normal(0, 0.03, 3)
        out.append((t, w, f))
    return out


def sweep_dirs_spin(n_az=900):
    elev = np.deg2rad(np.linspace(-15, 15, 16))
    az = np.linspace(0, 2 * np.pi, n_az, endpoint=False)
    A, E = np.meshgrid(az, elev, indexing="ij")  # time follows azimuth
    d = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)
    frac = np.repeat(np.arange(n_az) / n_az, len(elev))
    return d, frac


def sweep_dirs_narrow(rng, n=12000, half_deg=50.0, n_times=418):
    # Lidar frame: x forward; a non-repetitive pattern in a +-half_deg cone,
    # times quantized like the X2's E1R (418 unique per sweep).
    a = np.deg2rad(rng.uniform(-half_deg, half_deg, n))
    e = np.deg2rad(rng.uniform(-half_deg, half_deg, n))
    d = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1)
    frac = np.sort(rng.integers(0, n_times, n)) / n_times
    return d, frac
