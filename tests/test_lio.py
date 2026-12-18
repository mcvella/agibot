"""Lidar-inertial odometry (``agibot_x2.lio``, a port of DLIO) and the ``x2-lio`` movement sensor.

The library is built for this machine first when a C++ compiler and Eigen are present;
without them the tests that need it are skipped.
"""

import asyncio
import functools
import math
import os
import shutil
import subprocess
import time
from types import SimpleNamespace

import lio_scene as scene
import numpy as np
import pytest

from agibot_x2 import lio

NATIVE_BUILD = os.path.join(os.path.dirname(lio.__file__), "native", "build.sh")


def _build_if_missing() -> bool:
    if lio.available():
        return True
    if not shutil.which(os.environ.get("CXX", "c++")):
        return False
    done = subprocess.run([NATIVE_BUILD], capture_output=True, text=True)
    return done.returncode == 0 and lio.available()


needs_lib = pytest.mark.skipif(not _build_if_missing(), reason="lio library not built (needs a C++ compiler and Eigen)")

X2_LIDAR = lio.mount(0.0984, 0.0012, 0.9822, -0.0114, -0.0232, -1.5837)
X2_IMU = lio.mount(0.0984, 0.0012, 0.9822, 2.393658610320619, -1.5475105483048928, -2.4058114291314627)


def _quat_to_R(w, x, y, z):
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


SWEEP_S = 0.095


@functools.lru_cache(maxsize=None)
def _scene(imu_rate=200.0, t_end=20.0, seed=1):
    """The simulated robot's IMU samples and lidar sweeps. Made once: casting the rays is the slow part."""
    rng = np.random.default_rng(seed)
    imu = scene.imu_samples(imu_rate, X2_IMU, t_end + 0.5, rng, np.array([0.004, -0.006, 0.008]), np.array([0.05, -0.03, 0.04]))
    sweeps = []
    for t0 in np.arange(0.05, t_end, 0.1):
        d_l, frac = scene.sweep_dirs_narrow(rng)
        tp = t0 + frac * SWEEP_S
        P, R = scene.truth(tp)
        Rl = np.einsum("nij,jk->nik", R, X2_LIDAR[:3, :3])
        origin = P + np.einsum("nij,j->ni", R, X2_LIDAR[:3, 3])
        r = scene.raycast(origin, np.einsum("nij,nj->ni", Rl, d_l))
        keep = np.isfinite(r) & (r < 40.0)
        r = r + rng.normal(0, 0.01, r.shape)
        sweeps.append((float(t0), (d_l * r[:, None])[keep].astype(np.float32), (frac * SWEEP_S)[keep].astype(np.float32)))
    return imu, sweeps


def _run(odo, imu_rate=200.0, imu_map=None, keep_sweep=None):
    """Feed the simulated robot. For each registered sweep: how far its pose is from the true one
    (meters, degrees; each relative to its first) and its time.

    ``imu_map`` changes an IMU sample ``(t, gyro, accel)`` or drops it (``None``); ``keep_sweep``
    says which sweeps, by start time, reach the estimator.
    """
    imu, sweeps = _scene(imu_rate)
    est, tru, stamps = [], [], []
    k = 0
    for t0, xyz, rel in sweeps:
        while k < len(imu) and imu[k][0] <= t0 + SWEEP_S + 0.01:
            sample = imu[k] if imu_map is None else imu_map(imu[k])
            k += 1
            if sample is not None:
                odo.add_imu(*sample)
        if keep_sweep is not None and not keep_sweep(t0):
            continue
        if odo.add_cloud(t0, xyz, rel):
            lp = odo.lidar_pose()
            Pt, Rt = scene.truth(np.array([lp["stamp"]]))
            est.append((np.array([lp["x"], lp["y"], lp["z"]]), _quat_to_R(lp["qw"], lp["qx"], lp["qy"], lp["qz"])))
            tru.append((Pt[0], Rt[0]))
            stamps.append(lp["stamp"])
    (p0e, R0e), (p0t, R0t) = est[0], tru[0]
    pos, rot = [], []
    for (pe, Re), (pt, Rt) in zip(est, tru):
        pos.append(np.linalg.norm(R0e.T @ (pe - p0e) - R0t.T @ (pt - p0t)))
        rel = (R0e.T @ Re).T @ (R0t.T @ Rt)
        rot.append(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(rel) - 1) / 2)))))
    return np.array(pos), np.array(rot), np.array(stamps)


def _x2(**params):
    return lio.Lio({"keyframe_by_view": 1, **params}, lidar_mount=X2_LIDAR, imu_mount=X2_IMU)


# The estimator as it was before it looked after itself: DLIO's observer and no checks.
UNGUARDED = {"geo_bounded": 0, "imu_max_dt": 0, "max_speed": 0}


@needs_lib
def test_a_narrow_sideways_lidar_with_a_fast_imu_follows_the_robot():
    odo = lio.Lio({"keyframe_by_view": 1}, lidar_mount=X2_LIDAR, imu_mount=X2_IMU)
    pos, rot, _ = _run(odo, 200.0)
    status = odo.status()
    assert status["initialized"] and status["imu_calibrated"]
    assert status["registered"] >= 0.8 * status["frames"]
    assert np.all(np.isfinite(pos))
    assert pos.mean() < 0.10 and rot.mean() < 1.0
    # A few keyframes, far under the cap: none is dropped.
    assert 1 <= status["keyframes"] <= 10 and status["keyframes_dropped"] == 0


@needs_lib
def test_past_the_keyframe_cap_the_far_keyframes_go_and_the_robot_is_still_followed():
    # One X2 whose estimate ran away kept a keyframe for every sweep: 9,000 of them and 8 GB.
    # Here the cap is one, so every new keyframe drops the one the robot has left behind.
    odo = lio.Lio({"keyframe_by_view": 1, "max_keyframes": 1}, lidar_mount=X2_LIDAR, imu_mount=X2_IMU)
    pos, rot, _ = _run(odo, 200.0)
    status = odo.status()
    assert status["keyframes"] == 1
    assert status["keyframes_dropped"] >= 2
    assert status["submap_keyframes"] == 1
    assert status["registered"] >= 0.8 * status["frames"]
    assert np.all(np.isfinite(pos))
    assert pos.mean() < 0.10 and rot.mean() < 1.0


@needs_lib
def test_sweeps_that_come_late_do_not_send_the_estimate_away():
    # A busy robot hands over two sweeps a second instead of ten. DLIO's observer corrects by
    # gain * time since the last sweep * error: past 0.4 s that overshoots more each time.
    def two_a_second(t0):
        return t0 < 8.0 or t0 > 16.0 or round(t0 * 10) % 5 == 0

    pos, rot, _ = _run(_x2(), keep_sweep=two_a_second)
    assert pos.max() < 0.15 and rot.max() < 2.0
    # Without the bound on the corrections the same sweeps take it tens of meters off.
    pos, _, _ = _run(_x2(**UNGUARDED), keep_sweep=two_a_second)
    assert pos.max() > 5.0


@needs_lib
def test_an_estimate_that_runs_away_is_taken_back_to_where_it_last_made_sense():
    # 20 ms of an absurd acceleration: the state leaves at 2 km/s.
    def kick(sample):
        t, gyro, accel = sample
        return (t, gyro, accel + np.array([1e5, 0.0, 0.0])) if 10.0 <= t < 10.02 else sample

    odo = _x2()
    pos, rot, stamps = _run(odo, imu_map=kick)
    status = odo.status()
    assert status["recoveries"] >= 1
    # No keyframe was left where the runaway went, and it follows the robot again.
    assert status["keyframes"] <= 5
    assert pos.max() < 0.5
    after = (stamps > 10.5) & (stamps < 19.0)  # the simulated run's last second is its hardest, fault or not
    assert pos[after].max() < 0.10 and rot[after].max() < 1.5
    # Unchecked, it never comes back.
    gone = _x2(**UNGUARDED)
    pos, _, _ = _run(gone, imu_map=kick)
    assert pos[-1] > 1000.0 and gone.status()["recoveries"] == 0


@needs_lib
def test_imu_samples_after_a_gap_or_that_are_not_numbers_are_not_integrated():
    def faulty(sample):
        t, gyro, accel = sample
        if 10.0 <= t < 12.0:
            return None  # two seconds without the IMU
        if 14.0 <= t < 14.1:
            return (t, gyro * np.nan, accel)
        return sample

    odo = _x2()
    pos, rot, _ = _run(odo, imu_map=faulty)
    status = odo.status()
    assert status["imu_gaps"] == 1 and status["imu_bad"] == 20
    assert status["recoveries"] == 0
    assert np.all(np.isfinite(pos))
    assert pos.max() < 0.15 and rot.max() < 2.0


@needs_lib
def test_parameters_are_checked_by_name():
    with pytest.raises(ValueError, match="unknown lio parameters: voxel_size"):
        lio.Lio({"voxel_size": 0.2})
    odo = lio.Lio({"voxel_res": 0.2, "keyframe_by_view": 1})
    assert odo.status()["frames"] == 0
    assert odo.pose()["qw"] == pytest.approx(1.0)
    odo.close()
    assert odo.status() == {} and odo.add_cloud(0.0, np.zeros((5, 3), np.float32)) is False


def test_mount_follows_nav_stacks_convention():
    # theta then pitch then roll: a lidar on its side (roll -90 deg) sees its +Y as base_link's -Z
    T = lio.mount(0.1, 0.0, 1.0, 0.0, 0.0, -math.pi / 2)
    assert T[:3, 3].tolist() == [0.1, 0.0, 1.0]
    np.testing.assert_allclose(T[:3, :3] @ [0.0, 1.0, 0.0], [0.0, 0.0, -1.0], atol=1e-12)
    np.testing.assert_allclose(lio.mount(theta=math.pi / 2)[:3, :3] @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)


# --- the x2-lio movement sensor -----------------------------------------------------


def _imu_msg(t, gyro, accel):
    sec = int(t)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9)))),
        angular_velocity=SimpleNamespace(x=gyro[0], y=gyro[1], z=gyro[2]),
        linear_acceleration=SimpleNamespace(x=accel[0], y=accel[1], z=accel[2]),
    )


def _cloud_msg(t, xyz, rel):
    """A PointCloud2 like the X2's: x y z float32 and a float64 nanosecond time after the stamp."""
    n = len(xyz)
    rec = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("pad", "<f4"), ("timestamp", "<f8")])
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec["timestamp"] = rel.astype(np.float64) * 1e9
    sec = int(t)
    fields = [
        SimpleNamespace(name="x", offset=0, datatype=7, count=1),
        SimpleNamespace(name="y", offset=4, datatype=7, count=1),
        SimpleNamespace(name="z", offset=8, datatype=7, count=1),
        SimpleNamespace(name="timestamp", offset=16, datatype=8, count=1),
    ]
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9)))),
        fields=fields,
        is_bigendian=False,
        point_step=24,
        width=n,
        height=1,
        row_step=24 * n,
        data=rec.tobytes(),
    )


def test_a_cloud_message_becomes_points_and_their_times():
    from agibot_x2.lio_odometry import cloud_arrays

    xyz = np.array([[1.0, 2.0, 3.0], [np.nan, 0.0, 0.0], [4.0, 5.0, 6.0]], np.float32)
    rel = np.array([0.01, 0.02, 0.05])
    t_first, pts, times = cloud_arrays(_cloud_msg(100.5, xyz, rel))
    # The first kept point's time, on the stamp's clock; the NaN point is dropped.
    assert t_first == pytest.approx(100.51)
    np.testing.assert_allclose(pts, [[1, 2, 3], [4, 5, 6]])
    np.testing.assert_allclose(times, [0.0, 0.04], atol=1e-6)


@needs_lib
def test_the_movement_sensor_serves_the_estimate_fed_from_ros(x2ros):
    from viam.proto.app.robot import ComponentConfig
    from viam.utils import dict_to_struct

    from agibot_x2.lidar import TOPIC as LIDAR_TOPIC
    from agibot_x2.lio_odometry import IMU_TOPIC, X2LioOdometry

    cfg = ComponentConfig(name="lio", attributes=dict_to_struct({"max_scan_age_s": 1e9, "max_imu_age_s": 1e9}))
    sensor = X2LioOdometry.new(cfg, {})
    try:
        # Not started: readings fail rather than report a pose.
        with pytest.raises(RuntimeError, match="starting"):
            asyncio.run(sensor.get_position())
        rng = np.random.default_rng(3)
        imu = scene.imu_samples(200.0, X2_IMU, 8.5, rng, np.zeros(3), np.zeros(3))
        imu_stream, lidar_stream = x2ros.streams[IMU_TOPIC], x2ros.streams[LIDAR_TOPIC]
        # Step the worker here instead of on its thread, so the test decides when messages are taken.
        sensor._worker._stop.set()  # noqa: SLF001
        sensor._worker._thread.join()  # noqa: SLF001
        k = 0
        for t0 in np.arange(0.05, 8.0, 0.1):
            while k < len(imu) and imu[k][0] <= t0 + 0.105:
                imu_stream.push(_imu_msg(1000.0 + imu[k][0], imu[k][1], imu[k][2]))
                k += 1
            d_l, frac = scene.sweep_dirs_narrow(rng)
            P, R = scene.truth(t0 + frac * 0.095)
            Rl = np.einsum("nij,jk->nik", R, X2_LIDAR[:3, :3])
            r = scene.raycast(P + np.einsum("nij,j->ni", R, X2_LIDAR[:3, 3]), np.einsum("nij,nj->ni", Rl, d_l))
            keep = np.isfinite(r) & (r < 40.0)
            lidar_stream.push(_cloud_msg(1000.0 + t0, (d_l * r[:, None])[keep].astype(np.float32), (frac * 0.095)[keep]))
            sensor._worker.step()  # noqa: SLF001 - the worker thread would do this
        status = asyncio.run(sensor.do_command({"command": "status"}))
        assert status["estimator"]["initialized"] and status["counts"]["registered"] > 20
        geo, alt = asyncio.run(sensor.get_position())
        Pt, _ = scene.truth(np.array([7.95]))
        P0, _ = scene.truth(np.array([0.0]))
        # Its frame starts where the robot stood: the distance moved matches the truth.
        assert math.hypot(geo.longitude, geo.latitude) == pytest.approx(np.linalg.norm((Pt[0] - P0[0])[:2]), abs=0.15)
        props = asyncio.run(sensor.get_properties())
        assert props.position_supported and props.orientation_supported and not props.compass_heading_supported
        asyncio.run(sensor.get_orientation())
        asyncio.run(sensor.get_linear_velocity())
    finally:
        asyncio.run(sensor.close())


def test_a_stale_estimate_raises_instead_of_reporting_a_frozen_pose():
    from agibot_x2.lio_odometry import X2LioOdometry

    sensor = X2LioOdometry("lio")
    sensor._max_imu_age_s, sensor._max_scan_age_s = 0.5, 2.0  # noqa: SLF001
    now = time.monotonic()
    state = {"x": 1.0, "y": 2.0, "z": 0.0, "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0}
    sensor._worker = SimpleNamespace(lost="", snapshot=lambda: (state, {"initialized": True}, now - 5.0, now))  # noqa: SLF001
    with pytest.raises(RuntimeError, match="no IMU sample"):
        asyncio.run(sensor.get_position())
    sensor._worker = SimpleNamespace(lost="", snapshot=lambda: (state, {"initialized": True}, now, now - 5.0))  # noqa: SLF001
    with pytest.raises(RuntimeError, match="no registered lidar sweep"):
        asyncio.run(sensor.get_position())
    sensor._worker = SimpleNamespace(lost="", snapshot=lambda: (state, {"initialized": True}, now, now))  # noqa: SLF001
    geo, _ = asyncio.run(sensor.get_position())
    assert (geo.longitude, geo.latitude) == (1.0, 2.0)


def _detached_sensor(x2ros):
    """An ``x2-lio`` whose worker is stepped by the test, on a clock the test sets."""
    from viam.proto.app.robot import ComponentConfig
    from viam.utils import dict_to_struct

    from agibot_x2.lidar import TOPIC as LIDAR_TOPIC
    from agibot_x2.lio_odometry import IMU_TOPIC, X2LioOdometry

    cfg = ComponentConfig(name="lio", attributes=dict_to_struct({"max_scan_age_s": 1e9, "max_imu_age_s": 1e9}))
    sensor = X2LioOdometry.new(cfg, {})
    worker = sensor._worker  # noqa: SLF001
    worker._stop.set()  # noqa: SLF001
    worker._thread.join()  # noqa: SLF001
    clock = SimpleNamespace(t=0.0)
    worker._now = lambda: clock.t  # noqa: SLF001
    return sensor, worker, clock, x2ros.streams[IMU_TOPIC], x2ros.streams[LIDAR_TOPIC]


def _drive(x2ros, ahead, until=12.0):
    """The simulated robot through the worker, its sensors stamped by a clock ``ahead(t)`` seconds ahead."""
    sensor, worker, clock, imu_stream, lidar_stream = _detached_sensor(x2ros)
    try:
        imu, sweeps = _scene()
        k = 0
        for t0, xyz, rel in sweeps:
            if t0 > until:
                break
            while k < len(imu) and imu[k][0] <= t0 + SWEEP_S + 0.01:
                t = imu[k][0]
                imu_stream.push(_imu_msg(1000.0 + t + ahead(t), imu[k][1], imu[k][2]))
                k += 1
            lidar_stream.push(_cloud_msg(1000.0 + t0 + ahead(t0), xyz, rel))
            clock.t = t0 + SWEEP_S + 0.01
            worker.step()
        status = asyncio.run(sensor.do_command({"command": "status"}))
        geo, _ = asyncio.run(sensor.get_position())
        return status, math.hypot(geo.longitude, geo.latitude), clock.t
    finally:
        asyncio.run(sensor.close())


@needs_lib
def test_a_step_of_the_sensors_clock_does_not_reach_the_estimator(x2ros):
    # One X2's clock was put 5 s forward every hour and back within the second. The estimator
    # integrated an IMU sample over the 5 s, got none it would take for the next 5, and ran away.
    steady, moved_steady, _ = _drive(x2ros, lambda t: 0.0)
    stepped, moved, t_end = _drive(x2ros, lambda t: 5.04 if 8.0 <= t < 9.0 else 0.0)
    assert stepped["clock"]["steps"] == 2
    assert stepped["clock"]["last_step_s"] == pytest.approx(-5.04, abs=0.01)
    assert stepped["clock"]["shift_s"] == pytest.approx(0.0, abs=0.01)
    # Nothing was lost to it: the same sweeps registered, and no fault for the estimator to handle.
    assert stepped["counts"]["registered"] == steady["counts"]["registered"] > 50
    assert stepped["counts"]["imu"] == steady["counts"]["imu"]
    assert stepped["estimator"]["imu_gaps"] == 0 and stepped["estimator"]["recoveries"] == 0
    assert stepped["estimator"]["skipped_stale"] == 0
    # And it is where the robot is.
    Pt, _ = scene.truth(np.array([t_end]))
    P0, _ = scene.truth(np.array([0.0]))
    true_moved = np.linalg.norm((Pt[0] - P0[0])[:2])
    assert moved == pytest.approx(true_moved, abs=0.15) and moved_steady == pytest.approx(true_moved, abs=0.15)


class _FakeLio:
    """An estimator the test steers: whether it registers sweeps, and how often it has recovered."""

    made: list = []

    def __init__(self):
        self.registers = False
        self.recoveries = 0
        self.closed = False
        _FakeLio.made.append(self)

    def add_imu(self, *args):
        pass

    def add_cloud(self, *args):
        return self.registers

    def pose(self):
        return {"x": 1.0, "y": 2.0, "z": 0.0, "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0}

    def status(self):
        return {"initialized": True, "recoveries": self.recoveries}

    def close(self):
        self.closed = True


def _fake_worker(x2ros):
    from agibot_x2.lidar import TOPIC as LIDAR_TOPIC
    from agibot_x2.lio_odometry import IMU_TOPIC, X2LioOdometry, _Worker

    _FakeLio.made = []
    worker = _Worker(_FakeLio(), LIDAR_TOPIC, IMU_TOPIC, _FakeLio)
    worker._stop.set()  # noqa: SLF001
    worker._thread.join()  # noqa: SLF001
    clock = SimpleNamespace(t=0.0)
    worker._now = lambda: clock.t  # noqa: SLF001
    sensor = X2LioOdometry("lio")
    sensor._max_imu_age_s = sensor._max_scan_age_s = 1e9  # noqa: SLF001
    sensor._worker = worker  # noqa: SLF001
    imu_stream, lidar_stream = x2ros.streams[IMU_TOPIC], x2ros.streams[LIDAR_TOPIC]
    xyz = np.ones((80, 3), np.float32)

    def tick(gyro):
        """A tenth of a second: one IMU sample with the body turning at ``gyro`` rad/s, and one sweep."""
        clock.t += 0.1
        imu_stream.push(_imu_msg(1000.0 + clock.t, (0.0, 0.0, gyro), (0.0, 0.0, 9.8)))
        lidar_stream.push(_cloud_msg(1000.0 + clock.t - 0.1, xyz, np.zeros(80)))
        worker.step()

    return worker, sensor, tick


def test_an_estimator_that_registers_nothing_is_started_again_once_the_robot_stands_still(x2ros):
    worker, sensor, tick = _fake_worker(x2ros)
    first = _FakeLio.made[0]
    # Sweeps arrive and none registers, the robot turning all the while.
    for _ in range(99):
        tick(0.5)
    assert not worker.lost
    for _ in range(5):
        tick(0.5)
    assert "no sweep registered for 10 s" in worker.lost
    with pytest.raises(RuntimeError, match="lio lost track .* starts again once the robot stands still"):
        asyncio.run(sensor.get_position())
    assert asyncio.run(sensor.do_command({"command": "status"}))["lost"] == worker.lost
    # Still turning: its IMU could not be calibrated now. It waits.
    for _ in range(30):
        tick(0.5)
    assert worker.lost and len(_FakeLio.made) == 1
    # A second of standing still, and a new estimator takes over.
    for _ in range(9):
        tick(0.01)
    assert len(_FakeLio.made) == 1
    for _ in range(3):
        tick(0.01)
    assert not worker.lost and len(_FakeLio.made) == 2
    assert first.closed and worker.odo is _FakeLio.made[1]
    assert worker.counts["restarts"] == 1
    # Until the new one has started, readings say so and not where the old one was.
    worker.status = {}
    with pytest.raises(RuntimeError, match="lio is starting"):
        asyncio.run(sensor.get_position())


def test_an_estimator_that_keeps_running_away_is_started_again(x2ros):
    worker, sensor, tick = _fake_worker(x2ros)
    first = _FakeLio.made[0]
    first.registers = True
    for _ in range(50):
        tick(0.01)
    # One runaway undone is the estimator looking after itself.
    first.recoveries = 1
    for _ in range(150):
        tick(0.01)
    assert not worker.lost and len(_FakeLio.made) == 1
    # Three in ten seconds, and it is not finding its way back.
    for _ in range(3):
        first.recoveries += 1
        for _ in range(20):
            tick(0.01)
    assert not worker.lost and len(_FakeLio.made) == 2 and worker.counts["restarts"] == 1
    assert first.closed
