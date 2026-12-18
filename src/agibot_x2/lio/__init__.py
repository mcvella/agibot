"""Lidar-inertial odometry: a port of DLIO (Chen, Nemiroff and Lopez, ICRA 2023), loaded with ctypes.

The C++ library (``native/``, MIT, see ``native/LICENSE-DLIO``) registers every lidar sweep
against a local map of recent keyframes in 6 DoF, with the lidar's own IMU predicting the
motion between sweeps and placing each point where the lidar was when it measured it.
``native/build.sh`` compiles it to ``_lio.<os>-<arch>.so`` next to this file.

    odo = Lio({"voxel_res": 0.25}, lidar_mount=mount(...), imu_mount=mount(...))
    odo.add_imu(t, gyro_rad_s, accel_m_s2)
    odo.add_cloud(t_first_point, xyz, seconds_after_first_point)
    odo.pose()   # base_link in the odometry frame

Calls are serialized by a lock; ctypes lets other Python threads run while a call is in C.
"""

import ctypes
import math
import os
import platform
import threading
from typing import Any, Dict, Optional, Sequence

import numpy as np

POSE_FIELDS = ("stamp", "x", "y", "z", "qw", "qx", "qy", "qz", "vx", "vy", "vz", "wx", "wy", "wz")
STATUS_FIELDS = (
    "frames",
    "registered",
    "skipped_no_imu",
    "skipped_few_points",
    "skipped_stale",
    "bad_time_sync",
    "imu_extrapolated",
    "imu_samples",
    "imu_calibrated",
    "initialized",
    "keyframes",
    "submap_keyframes",
    "submap_points",
    "source_points",
    "raw_points",
    "last_fitness",
    "last_iterations",
    "last_correspondences",
    "last_converged",
    "last_ms",
    "total_ms",
    "keyframe_thresh_dist",
    "max_corr_dist",
    "keyframes_dropped",
    "imu_gaps",
    "imu_bad",
    "recoveries",
)
_BOOLS = {"imu_calibrated", "initialized", "last_converged"}
_FLOATS = {"last_fitness", "last_ms", "total_ms", "keyframe_thresh_dist", "max_corr_dist"}

_dbl = ctypes.POINTER(ctypes.c_double)
_flt = ctypes.POINTER(ctypes.c_float)
_lib: Any = None
_lib_lock = threading.Lock()


class LioUnavailableError(RuntimeError):
    pass


def library_path() -> str:
    tag = f"{platform.system().lower()}-{platform.machine().lower()}"
    if tag == "darwin-x86_64":
        tag = "darwin-x86_64"
    return os.path.join(os.path.dirname(__file__), f"_lio.{tag}.so")


def _load() -> Any:
    global _lib
    with _lib_lock:
        if _lib is not None:
            return _lib
        path = library_path()
        if not os.path.exists(path):
            raise LioUnavailableError(f"{os.path.basename(path)} is not built for this machine; run src/agibot_x2/lio/native/build.sh")
        lib = ctypes.CDLL(path)
        lib.lio_new.restype = ctypes.c_void_p
        lib.lio_free.argtypes = [ctypes.c_void_p]
        lib.lio_set.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double]
        lib.lio_set.restype = ctypes.c_int
        lib.lio_set_mount.argtypes = [ctypes.c_void_p, ctypes.c_char_p, _dbl]
        lib.lio_set_mount.restype = ctypes.c_int
        lib.lio_start.argtypes = [ctypes.c_void_p]
        lib.lio_start.restype = ctypes.c_int
        lib.lio_add_imu.argtypes = [ctypes.c_void_p, ctypes.c_double, _dbl, _dbl]
        lib.lio_add_cloud.argtypes = [ctypes.c_void_p, ctypes.c_double, _flt, _flt, ctypes.c_size_t]
        lib.lio_add_cloud.restype = ctypes.c_int
        for name in ("lio_pose", "lio_lidar_pose", "lio_status"):
            getattr(lib, name).argtypes = [ctypes.c_void_p, _dbl]
        _lib = lib
        return lib


def available() -> bool:
    try:
        _load()
        return True
    except (LioUnavailableError, OSError):
        return False


def mount(x: float = 0.0, y: float = 0.0, z: float = 0.0, theta: float = 0.0, pitch: float = 0.0, roll: float = 0.0) -> np.ndarray:
    """base_link <- sensor as a 4x4, from nav-stack's mount convention: R = Rz(theta) Ry(pitch) Rx(roll), radians."""
    cz, sz = math.cos(theta), math.sin(theta)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cx, sx = math.cos(roll), math.sin(roll)
    rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    out = np.eye(4)
    out[:3, :3] = rz @ ry @ rx
    out[:3, 3] = (x, y, z)
    return out


class Lio:
    def __init__(
        self, params: Optional[Dict[str, float]] = None, *, lidar_mount: Optional[np.ndarray] = None, imu_mount: Optional[np.ndarray] = None
    ):
        self._lib = _load()
        self._lock = threading.Lock()
        self._h = self._lib.lio_new()
        unknown = [k for k, v in (params or {}).items() if not self._lib.lio_set(self._h, k.encode(), float(v))]
        if unknown:
            self._lib.lio_free(self._h)
            self._h = None
            raise ValueError(f"unknown lio parameters: {', '.join(sorted(unknown))}")
        for which, T in (("lidar", lidar_mount), ("imu", imu_mount)):
            if T is not None:
                arr = np.ascontiguousarray(np.asarray(T, dtype=np.float64).reshape(4, 4))
                self._lib.lio_set_mount(self._h, which.encode(), arr.ctypes.data_as(_dbl))
        if not self._lib.lio_start(self._h):
            raise RuntimeError("lio failed to start")
        self._pose_buf = (ctypes.c_double * 17)()
        self._status_buf = (ctypes.c_double * 32)()

    def close(self) -> None:
        with self._lock:
            if self._h:
                self._lib.lio_free(self._h)
                self._h = None

    def __del__(self):
        try:
            self.close()
        except Exception:  # noqa: BLE001
            pass

    def add_imu(self, t: float, gyro: Sequence[float], accel: Sequence[float]) -> None:
        g = (ctypes.c_double * 3)(*map(float, gyro))
        a = (ctypes.c_double * 3)(*map(float, accel))
        with self._lock:
            if self._h:
                self._lib.lio_add_imu(self._h, float(t), g, a)

    def add_cloud(self, t_first: float, xyz: np.ndarray, rel_times: Optional[np.ndarray] = None) -> bool:
        pts = np.ascontiguousarray(xyz, dtype=np.float32).reshape(-1, 3)
        times = None if rel_times is None else np.ascontiguousarray(rel_times, dtype=np.float32).reshape(-1)
        if times is not None and len(times) != len(pts):
            raise ValueError("rel_times must have one value per point")
        with self._lock:
            if not self._h:
                return False
            return bool(
                self._lib.lio_add_cloud(
                    self._h,
                    float(t_first),
                    pts.ctypes.data_as(_flt),
                    None if times is None else times.ctypes.data_as(_flt),
                    len(pts),
                )
            )

    def _pose(self, fn: Any) -> Dict[str, float]:
        with self._lock:
            if not self._h:
                return {}
            fn(self._h, self._pose_buf)
            vals = list(self._pose_buf)
        return dict(zip(POSE_FIELDS, vals))

    def pose(self) -> Dict[str, float]:
        """The estimator's state: base_link position, orientation (w, x, y, z), world velocity and body angular rate."""
        return self._pose(self._lib.lio_pose)

    def lidar_pose(self) -> Dict[str, float]:
        """The last sweep's registration, at that sweep's time."""
        return self._pose(self._lib.lio_lidar_pose)

    def status(self) -> Dict[str, Any]:
        with self._lock:
            if not self._h:
                return {}
            self._lib.lio_status(self._h, self._status_buf)
            vals = list(self._status_buf)
        out: Dict[str, Any] = {}
        for k, v in zip(STATUS_FIELDS, vals):
            out[k] = bool(v) if k in _BOOLS else (round(v, 6) if k in _FLOATS else int(v))
        return out
