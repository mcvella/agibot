"""Movement sensor model for lidar-inertial odometry from the X2's chest lidar and its IMU.

A worker thread takes every IMU sample (about 130 Hz) and every lidar sweep (10 Hz) from
ROS and feeds them to the ported DLIO estimator (``agibot_x2.lio``). The movement sensor
serves its newest state: position in the odometry frame (fixed where the estimator
started: +X forward, +Y left, +Z up, gravity-aligned), orientation, and velocity in the
body's axes (+X forward), the same axes as ``x2-leg-odometry``.

A reading that would be stale (no IMU sample within ``max_imu_age_s``, or no registered
sweep within ``max_scan_age_s``) raises, so a consumer notices instead of following a
frozen pose.
"""

import math
import threading
import time
from typing import Any, ClassVar, Dict, List, Mapping, Optional, Tuple

import numpy as np
from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes, struct_to_dict

from agibot_g2.kinematics import quat_to_ov
from agibot_g2.lidar import _fields, _records

from . import lio, ros
from .lidar import TOPIC as LIDAR_TOPIC
from .lidar import TYPE as LIDAR_TYPE

LOGGER = getLogger(__name__)

IMU_TOPIC = "/aima/hal/sensor/lidar_chest_front/imu"
IMU_TYPE = "sensor_msgs/msg/Imu"
# The lidar's per-point time field: nanoseconds after the message's stamp.
POINT_TIME_FIELD = "timestamp"

# Where the X2 Ultra's chest lidar and its IMU sit in base_link (+X forward, +Y left, +Z up,
# on the floor), as nav-stack takes a mount: R = Rz(theta) Ry(pitch) Rx(roll), meters and
# radians. From the robot's frame system with the waist at rest (2026-12-14).
X2_LIDAR_MOUNT = {"x": 0.0984, "y": 0.0012, "z": 0.9822, "theta": -0.0114, "pitch": -0.0232, "roll": -1.5837}
X2_IMU_MOUNT = {"x": 0.0984, "y": 0.0012, "z": 0.9822, "theta": 2.393659, "pitch": -1.547511, "roll": -2.405811}
# Tuned on an X2 walk (100 degree view): a keyframe whenever no nearby one faces the same
# way, and a 0.3 m crop so a wall 0.6 m ahead still leaves points (see lio.hpp).
X2_PARAMS = {"keyframe_by_view": 1, "crop_size": 0.3, "voxel_res": 0.25}

_MOUNT_KEYS = ("x", "y", "z", "theta", "pitch", "roll")


def _mount(attrs: Mapping[str, Any], key: str, default: Mapping[str, float]) -> Dict[str, float]:
    given = attrs.get(key)
    if given is None:
        return dict(default)
    if not isinstance(given, Mapping):
        raise ValueError(f"{key} must be an object with {', '.join(_MOUNT_KEYS)}")
    unknown = set(given) - set(_MOUNT_KEYS)
    if unknown:
        raise ValueError(f"{key}: unknown keys {sorted(unknown)}; expected {', '.join(_MOUNT_KEYS)}")
    return {k: float(given.get(k, 0.0)) for k in _MOUNT_KEYS}


def _stamp(header: Any) -> float:
    return int(header.stamp.sec) + int(header.stamp.nanosec) * 1e-9


def _quat_rotate_inv(q: Tuple[float, float, float, float], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """``v`` (world) in the body's axes, for the body orientation ``q`` = (w, x, y, z)."""
    w, x, y, z = q[0], -q[1], -q[2], -q[3]
    vx, vy, vz = v
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    return (
        vx + 2.0 * (w * cx + y * cz - z * cy),
        vy + 2.0 * (w * cy + z * cx - x * cz),
        vz + 2.0 * (w * cz + x * cy - y * cx),
    )


def cloud_arrays(msg: Any) -> Optional[Tuple[float, np.ndarray, Optional[np.ndarray]]]:
    """``(t_first_point, xyz float32 Nx3, seconds after the first point or None)`` of a PointCloud2."""
    fields = _fields(msg)
    if not {"x", "y", "z"} <= set(fields):
        return None
    stamp = _stamp(msg.header)
    timed = POINT_TIME_FIELD in fields
    rec = _records(msg, ["x", "y", "z"] + ([POINT_TIME_FIELD] if timed else []))
    xyz = np.stack([rec["x"], rec["y"], rec["z"]], axis=1).astype(np.float32)
    keep = np.isfinite(xyz).all(axis=1) & (np.abs(xyz).sum(axis=1) > 0.0)
    xyz = xyz[keep]
    if not len(xyz):
        return None
    if not timed:
        return stamp, np.ascontiguousarray(xyz), None
    ts = rec[POINT_TIME_FIELD][keep].astype(np.float64)
    first = float(ts.min())
    # Nanoseconds after the stamp; a driver that writes absolute nanoseconds is taken as such.
    t_first = first * 1e-9 if first > 1e15 else stamp + first * 1e-9
    return t_first, np.ascontiguousarray(xyz), ((ts - first) * 1e-9).astype(np.float32)


class _Worker:
    """Feeds the estimator from ROS on its own thread and keeps its newest state."""

    def __init__(self, odo: "lio.Lio", lidar_topic: str, imu_topic: str):
        self.odo = odo
        self.lock = threading.Lock()
        self.state: Dict[str, float] = {}
        self.status: Dict[str, Any] = {}
        self.last_imu_at: Optional[float] = None  # monotonic
        self.last_scan_at: Optional[float] = None  # monotonic, a registered sweep
        self.counts = {"imu": 0, "clouds": 0, "registered": 0, "duplicates": 0, "errors": 0}
        self.last_error = ""
        self._last_imu_t = -math.inf
        self._last_cloud_t = -math.inf
        self._imu = ros.stream(imu_topic, IMU_TYPE, depth=400)
        self._lidar = ros.stream(lidar_topic, LIDAR_TYPE, depth=4)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="x2-lio", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.odo.close()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                busy = self.step()
            except Exception as e:  # noqa: BLE001 - keep going; counted and shown in status
                busy = False
                with self.lock:
                    self.counts["errors"] += 1
                    self.last_error = f"{type(e).__name__}: {e}"
                LOGGER.warning("lio: %s", self.last_error)
            if not busy:
                self._stop.wait(0.005)

    def step(self) -> bool:
        """Feed whatever has arrived: IMU first, then the sweeps (whose ends it covers)."""
        imus = self._imu.take_all()
        clouds = self._lidar.take_all()
        fed = 0
        for msg, _received in imus:
            t = _stamp(msg.header)
            if t <= self._last_imu_t:  # the same sample from a second discovery context
                self.counts["duplicates"] += 1
                continue
            self._last_imu_t = t
            g, a = msg.angular_velocity, msg.linear_acceleration
            self.odo.add_imu(t, (g.x, g.y, g.z), (a.x, a.y, a.z))
            fed += 1
        now = time.monotonic()
        if fed:
            state = self.odo.pose()
            with self.lock:
                self.state = state
                self.last_imu_at = now
                self.counts["imu"] += fed
        for msg, _received in clouds:
            t = _stamp(msg.header)
            if t <= self._last_cloud_t:
                self.counts["duplicates"] += 1
                continue
            self._last_cloud_t = t
            arrays = cloud_arrays(msg)
            if arrays is None:
                continue
            ok = self.odo.add_cloud(*arrays)
            status, state = self.odo.status(), self.odo.pose()
            with self.lock:
                self.counts["clouds"] += 1
                self.status = status
                self.state = state
                if ok:
                    self.counts["registered"] += 1
                    self.last_scan_at = time.monotonic()
        return bool(imus or clouds)

    def snapshot(self) -> Tuple[Dict[str, float], Dict[str, Any], Optional[float], Optional[float]]:
        with self.lock:
            return dict(self.state), dict(self.status), self.last_imu_at, self.last_scan_at


class X2LioOdometry(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-lio"

    def __init__(self, name: str):
        super().__init__(name)
        self._worker: Optional[_Worker] = None
        self._max_imu_age_s = 0.5
        self._max_scan_age_s = 2.0
        self._settings: Dict[str, Any] = {}
        self._unavailable = ""

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[List[str], List[str]]:
        attrs = struct_to_dict(config.attributes)
        _mount(attrs, "lidar_mount", X2_LIDAR_MOUNT)
        _mount(attrs, "imu_mount", X2_IMU_MOUNT)
        params = attrs.get("params", {})
        if not isinstance(params, Mapping):
            raise ValueError("params must be an object of lio parameters")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        lidar_mount = _mount(attrs, "lidar_mount", X2_LIDAR_MOUNT)
        imu_mount = _mount(attrs, "imu_mount", X2_IMU_MOUNT)
        params = {**X2_PARAMS, **{str(k): float(v) for k, v in (attrs.get("params") or {}).items()}}
        self._max_imu_age_s = float(attrs.get("max_imu_age_s", 0.5))
        self._max_scan_age_s = float(attrs.get("max_scan_age_s", 2.0))
        lidar_topic = str(attrs.get("lidar_topic", LIDAR_TOPIC))
        imu_topic = str(attrs.get("imu_topic", IMU_TOPIC))
        self._settings = {
            "lidar_topic": lidar_topic,
            "imu_topic": imu_topic,
            "lidar_mount": lidar_mount,
            "imu_mount": imu_mount,
            "params": params,
        }
        self._restart()

    def _restart(self) -> None:
        if self._worker is not None:
            self._worker.stop()
            self._worker = None
        s = self._settings
        try:
            odo = lio.Lio(s["params"], lidar_mount=lio.mount(**s["lidar_mount"]), imu_mount=lio.mount(**s["imu_mount"]))
        except lio.LioUnavailableError as e:
            # The rest of the module keeps working; readings and status say why this one cannot.
            self._unavailable = str(e)
            LOGGER.error("x2-lio: %s", e)
            return
        self._unavailable = ""
        self._worker = _Worker(odo, s["lidar_topic"], s["imu_topic"])

    async def close(self):
        if self._worker is not None:
            self._worker.stop()
            self._worker = None

    def _fresh_state(self) -> Dict[str, float]:
        """The newest state, or raise when the estimator has not started or has gone stale."""
        if self._worker is None:
            raise RuntimeError(f"lio is not running{': ' + self._unavailable if self._unavailable else ''}")
        state, status, imu_at, scan_at = self._worker.snapshot()
        now = time.monotonic()
        if not status.get("initialized") or not state:
            raise RuntimeError("lio is starting: it calibrates the IMU for about 3 s with the robot still, then needs a sweep")
        if imu_at is None or now - imu_at > self._max_imu_age_s:
            raise RuntimeError(f"lio is stale: no IMU sample for over {self._max_imu_age_s:.1f}s")
        if scan_at is None or now - scan_at > self._max_scan_age_s:
            raise RuntimeError(f"lio is stale: no registered lidar sweep for over {self._max_scan_age_s:.1f}s")
        return state

    @staticmethod
    def _quat(state: Dict[str, float]) -> Tuple[float, float, float, float]:
        return state["qw"], state["qx"], state["qy"], state["qz"]

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        # Not on the globe: as nav-stack reads a non-georeferenced pose, latitude is y and longitude x (meters).
        s = self._fresh_state()
        return GeoPoint(latitude=s["y"], longitude=s["x"]), s["z"]

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        s = self._fresh_state()
        x, y, z = _quat_rotate_inv(self._quat(s), (s["vx"], s["vy"], s["vz"]))
        return Vector3(x=x, y=y, z=z)

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        s = self._fresh_state()
        return Vector3(x=math.degrees(s["wx"]), y=math.degrees(s["wy"]), z=math.degrees(s["wz"]))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        raise NotImplementedError("lidar-inertial odometry reports no acceleration")

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the X2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        ox, oy, oz, theta = quat_to_ov(self._quat(self._fresh_state()))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=True,
            angular_velocity_supported=True,
            orientation_supported=True,
            position_supported=True,
            compass_heading_supported=False,
            linear_acceleration_supported=False,
        )

    async def get_accuracy(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Accuracy:
        return MovementSensor.Accuracy()

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        # one state for all of them, so they belong to the same instant
        s = self._fresh_state()
        q = self._quat(s)
        ox, oy, oz, theta = quat_to_ov(q)
        vx, vy, vz = _quat_rotate_inv(q, (s["vx"], s["vy"], s["vz"]))
        return {
            "position": GeoPoint(latitude=s["y"], longitude=s["x"]),
            "altitude": s["z"],
            "linear_velocity": Vector3(x=vx, y=vy, z=vz),
            "angular_velocity": Vector3(x=math.degrees(s["wx"]), y=math.degrees(s["wy"]), z=math.degrees(s["wz"])),
            "orientation": Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta),
        }

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "status":
            if self._worker is None:
                return {"running": False, "error": self._unavailable}
            state, status, imu_at, scan_at = self._worker.snapshot()
            now = time.monotonic()
            with self._worker.lock:
                counts = dict(self._worker.counts)
                last_error = self._worker.last_error
            return {
                "running": True,
                "estimator": status,
                "counts": counts,
                "imu_age_s": None if imu_at is None else round(now - imu_at, 3),
                "scan_age_s": None if scan_at is None else round(now - scan_at, 3),
                "pose": {k: round(v, 4) for k, v in state.items()},
                "last_error": last_error,
                "settings": self._settings,
            }
        if cmd == "reset":
            self._restart()
            return {"reset": True}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: status, reset")
