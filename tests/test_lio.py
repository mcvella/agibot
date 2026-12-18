"""Lidar-inertial odometry (``agibot_x2.lio``, a port of DLIO) and the ``x2-lio`` movement sensor.

The library is built for this machine first when a C++ compiler and Eigen are present;
without them the tests that need it are skipped.
"""

import asyncio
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


def _run(odo, imu_rate, t_end=20.0, seed=1):
    """Feed the simulated robot; the registered poses and the true ones, each relative to its first."""
    rng = np.random.default_rng(seed)
    imu = scene.imu_samples(imu_rate, X2_IMU, t_end + 0.5, rng, np.array([0.004, -0.006, 0.008]), np.array([0.05, -0.03, 0.04]))
    sweep_t = 0.095
    est, tru = [], []
    k = 0
    for t0 in np.arange(0.05, t_end, 0.1):
        while k < len(imu) and imu[k][0] <= t0 + sweep_t + 0.01:
            odo.add_imu(imu[k][0], imu[k][1], imu[k][2])
            k += 1
        d_l, frac = scene.sweep_dirs_narrow(rng)
        tp = t0 + frac * sweep_t
        P, R = scene.truth(tp)
        Rl = np.einsum("nij,jk->nik", R, X2_LIDAR[:3, :3])
        origin = P + np.einsum("nij,j->ni", R, X2_LIDAR[:3, 3])
        r = scene.raycast(origin, np.einsum("nij,nj->ni", Rl, d_l))
        keep = np.isfinite(r) & (r < 40.0)
        r = r + rng.normal(0, 0.01, r.shape)
        if odo.add_cloud(t0, (d_l * r[:, None])[keep].astype(np.float32), (frac * sweep_t)[keep].astype(np.float32)):
            lp = odo.lidar_pose()
            Pt, Rt = scene.truth(np.array([lp["stamp"]]))
            est.append((np.array([lp["x"], lp["y"], lp["z"]]), _quat_to_R(lp["qw"], lp["qx"], lp["qy"], lp["qz"])))
            tru.append((Pt[0], Rt[0]))
    (p0e, R0e), (p0t, R0t) = est[0], tru[0]
    pos, rot = [], []
    for (pe, Re), (pt, Rt) in zip(est, tru):
        pos.append(np.linalg.norm(R0e.T @ (pe - p0e) - R0t.T @ (pt - p0t)))
        rel = (R0e.T @ Re).T @ (R0t.T @ Rt)
        rot.append(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(rel) - 1) / 2)))))
    return np.array(pos), np.array(rot)


@needs_lib
def test_a_narrow_sideways_lidar_with_a_fast_imu_follows_the_robot():
    odo = lio.Lio({"keyframe_by_view": 1}, lidar_mount=X2_LIDAR, imu_mount=X2_IMU)
    pos, rot = _run(odo, 200.0)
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
    pos, rot = _run(odo, 200.0)
    status = odo.status()
    assert status["keyframes"] == 1
    assert status["keyframes_dropped"] >= 2
    assert status["submap_keyframes"] == 1
    assert status["registered"] >= 0.8 * status["frames"]
    assert np.all(np.isfinite(pos))
    assert pos.mean() < 0.10 and rot.mean() < 1.0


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
    sensor._worker = SimpleNamespace(snapshot=lambda: (state, {"initialized": True}, now - 5.0, now))  # noqa: SLF001
    with pytest.raises(RuntimeError, match="no IMU sample"):
        asyncio.run(sensor.get_position())
    sensor._worker = SimpleNamespace(snapshot=lambda: (state, {"initialized": True}, now, now - 5.0))  # noqa: SLF001
    with pytest.raises(RuntimeError, match="no registered lidar sweep"):
        asyncio.run(sensor.get_position())
    sensor._worker = SimpleNamespace(snapshot=lambda: (state, {"initialized": True}, now, now))  # noqa: SLF001
    geo, _ = asyncio.run(sensor.get_position())
    assert (geo.longitude, geo.latitude) == (1.0, 2.0)
