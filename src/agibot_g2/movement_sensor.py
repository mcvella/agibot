"""Movement sensor model for the G2: an IMU, plus a linear velocity.

The IMU only measures turn rate and acceleration. Linear velocity comes from one of:

* ``commanded_velocity`` (the default): the twist this module's ``g2-base`` last sent to the
  chassis. The GDK reports no wheel states, so this is the only forward speed available
  without AgiBot's SLAM.
* ``odometry``: AgiBot's SLAM (``Slam.get_odom_info``), which also gives pose. It logs
  "Slam odom is null" on every call when AgiBot's SLAM isn't running, so it is off by default.

Linear velocity uses Viam's convention, as ``Base.set_velocity`` does: y forward, x right.
"""

import math
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes, struct_to_dict

from . import base, gdk
from .kinematics import quat_to_ov

IMUS: Dict[str, str] = {
    "chassis": "kImuChassis",
    "chest": "kImuChest",
    "front": "kImuFront",
    "back": "kImuBack",
}


def _xyz(v: Any) -> Tuple[float, float, float]:
    return (float(gdk.get(v, "x", 0.0) or 0.0), float(gdk.get(v, "y", 0.0) or 0.0), float(gdk.get(v, "z", 0.0) or 0.0))


def _quat(q: Any) -> Tuple[float, float, float, float]:
    """GDK quaternion (x, y, z, w attributes) as (w, x, y, z)."""
    x, y, z = _xyz(q)
    return (float(gdk.get(q, "w", 1.0)), x, y, z)


def _unwrap(v: Any, key: str) -> Any:
    """Odometry fields are ROS-style ``pose.pose`` / ``twist.twist``; accept the flat form too."""
    inner = gdk.get(v, key)
    return inner if inner is not None else v


def _viam_velocity(forward: float, left: float, up: float = 0.0) -> Vector3:
    """A robot-frame velocity (the GDK's x forward, y left) in Viam's convention: y forward, x right."""
    return Vector3(x=-left, y=forward, z=up)


STANDARD_GRAVITY = 9.80665


def _chassis_imu_to_viam(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """A chassis IMU vector in Viam's base axes: x right, y forward, z up.

    Measured on G2-Genie: at rest gravity reads -1 on the IMU's z, and a counterclockwise spin
    reads negative on z, so it is mounted z-down. Its x and y are taken as forward and right
    (front-right-down, the usual z-down mount); only z was checked.
    """
    return (y, x, -z)


class G2MovementSensor(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-movementsensor"

    def __init__(self, name: str):
        super().__init__(name)
        self.imu = "chassis"
        self.timeout_ms = 1000.0
        self.odometry = False
        self.commanded_velocity = False

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        imu = attrs.get("imu", "chassis")
        if imu not in IMUS:
            raise ValueError(f"imu must be one of {sorted(IMUS)}, got {imu!r}")
        for key in ("odometry", "commanded_velocity"):
            if not isinstance(attrs.get(key, False), bool):
                raise ValueError(f"{key} must be true or false")
        if attrs.get("odometry") and attrs.get("commanded_velocity"):
            raise ValueError("odometry and commanded_velocity both give linear velocity; set only one")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.imu = str(attrs.get("imu", "chassis"))
        self.timeout_ms = float(attrs.get("timeout_ms", 1000.0))
        self.odometry = bool(attrs.get("odometry", False))
        # On unless odometry gives the linear velocity: without one, SLAM never sees the robot move forward.
        self.commanded_velocity = bool(attrs.get("commanded_velocity", not self.odometry))

    async def _odom(self) -> Any:
        if not self.odometry:
            raise NotImplementedError('odometry uses AgiBot\'s SLAM and is off; set "odometry": true to use it')
        odom = await gdk.call("Slam", "get_odom_info")
        if odom is None:
            raise RuntimeError("no odometry from the robot")
        return odom

    async def _imu(self, imu: Optional[str] = None) -> Any:
        imu = imu or self.imu
        if imu not in IMUS:
            raise ValueError(f"imu must be one of {sorted(IMUS)}, got {imu!r}")
        data = await gdk.call("Imu", "get_latest_imu", gdk.enum("ImuType", IMUS[imu]), self.timeout_ms)
        if data is None:
            raise TimeoutError(f"no {imu} IMU data within {self.timeout_ms:.0f} ms")
        return data

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        raise NotImplementedError("odometry is local x/y/z, not GPS; see position_meters in get_readings")

    def _commanded(self) -> Vector3:
        vx, vy, _ = base.commanded_twist()
        return _viam_velocity(vx, vy)

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        if self.commanded_velocity:
            return self._commanded()
        if not self.odometry:
            raise NotImplementedError(
                'the IMU measures no linear velocity; set "commanded_velocity": true (what the base sends) '
                'or "odometry": true (AgiBot\'s SLAM)'
            )
        twist = _unwrap(gdk.get(await self._odom(), "twist"), "twist")
        return _viam_velocity(*_xyz(gdk.get(twist, "linear")))

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        x, y, z = _xyz(gdk.get(await self._imu(), "angular_velocity"))
        if self.imu == "chassis":
            x, y, z = _chassis_imu_to_viam(x, y, z)
        return Vector3(x=math.degrees(x), y=math.degrees(y), z=math.degrees(z))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        x, y, z = _xyz(gdk.get(await self._imu(), "linear_acceleration"))
        if self.imu == "chassis":
            x, y, z = _chassis_imu_to_viam(x, y, z)
        # The GDK documents m/s², but G2-Genie's chassis, front and back IMUs all read 1.0 at rest: g.
        return Vector3(x=STANDARD_GRAVITY * x, y=STANDARD_GRAVITY * y, z=STANDARD_GRAVITY * z)

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the G2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        pose = _unwrap(gdk.get(await self._odom(), "pose"), "pose")
        ox, oy, oz, theta = quat_to_ov(_quat(gdk.get(pose, "orientation")))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=self.odometry or self.commanded_velocity,
            angular_velocity_supported=True,
            orientation_supported=self.odometry,
            position_supported=False,
            compass_heading_supported=False,
            linear_acceleration_supported=True,
        )

    async def get_accuracy(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Accuracy:
        return MovementSensor.Accuracy()

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        readings: Dict[str, Any] = {}
        if self.odometry:
            odom = await self._odom()
            pose = _unwrap(gdk.get(odom, "pose"), "pose")
            x, y, z = _xyz(gdk.get(pose, "position"))
            readings["position_meters"] = {"x": x, "y": y, "z": z}
            ox, oy, oz, theta = quat_to_ov(_quat(gdk.get(pose, "orientation")))
            readings["orientation"] = Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)
            twist = _unwrap(gdk.get(odom, "twist"), "twist")
            readings["linear_velocity"] = _viam_velocity(*_xyz(gdk.get(twist, "linear")))
            # The GDK spells it is_sliping.
            for key, name in (
                ("is_stationary", "is_stationary"),
                ("is_sliping", "is_slipping"),
                ("is_slipping", "is_slipping"),
                ("loc_confidence", "loc_confidence"),
                ("loc_state", "loc_state"),
                ("localization_confidence", "localization_confidence"),
                ("localization_state", "localization_state"),
            ):
                value = gdk.get(odom, key)
                if isinstance(value, (bool, int, float, str)):
                    readings[name] = value
        elif self.commanded_velocity:
            readings["linear_velocity"] = self._commanded()
        try:
            readings["angular_velocity"] = await self.get_angular_velocity()
            readings["linear_acceleration"] = await self.get_linear_acceleration()
        except Exception as e:  # noqa: BLE001 - linear velocity is still useful without the IMU
            if "linear_velocity" not in readings:
                raise
            readings["imu_error"] = str(e)
        return readings

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "odom":
            return {"odom": gdk.to_plain(await self._odom())}
        if cmd == "imu":
            # The raw message, in the IMU's own axes and units. "imu" reads another of the G2's IMUs.
            return {"imu": gdk.to_plain(await self._imu(str(command.get("imu") or self.imu)))}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: odom, imu")
