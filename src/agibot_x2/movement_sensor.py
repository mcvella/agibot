"""Movement sensor model for the X2: one of its IMUs, plus the GNSS fix when asked for."""

import math
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes, struct_to_dict

from agibot_g2.kinematics import quat_to_ov

from . import ros

IMUS: Dict[str, str] = {
    "torso": "/aima/hal/imu/torso/state",
    "chest": "/aima/hal/imu/chest/state",
    "lidar": "/aima/hal/sensor/lidar_chest_front/imu",
    "rgbd": "/aima/hal/sensor/rgbd_head_front/imu",
    "stereo": "/aima/hal/sensor/stereo_head_front/imu",
}
IMU_TYPE = "sensor_msgs/msg/Imu"
GNSS_TOPIC = "/aima/hal/sensor/gnss"
GNSS_TYPE = "sensor_msgs/msg/NavSatFix"


def _xyz(v: Any) -> Tuple[float, float, float]:
    return float(v.x), float(v.y), float(v.z)


def _has_orientation(q: Any) -> bool:
    """False for the quaternions an IMU without an orientation sends: all zero, or exactly the identity."""
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    return not (x == 0.0 and y == 0.0 and z == 0.0 and w in (0.0, 1.0))


class X2MovementSensor(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-movementsensor"

    def __init__(self, name: str):
        super().__init__(name)
        self.imu = "torso"
        self.gnss = False

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        imu = attrs.get("imu", "torso")
        if imu not in IMUS:
            raise ValueError(f"imu must be one of {sorted(IMUS)}, got {imu!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.imu = str(attrs.get("imu", "torso"))
        self.gnss = bool(attrs.get("gnss", False))

    async def _imu(self) -> Any:
        return await ros.latest(IMUS[self.imu], IMU_TYPE, timeout=2.0, max_age=1.0)

    async def _fix(self) -> Any:
        if not self.gnss:
            raise NotImplementedError("position needs gnss: true (X2 Ultra GNSS module)")
        return await ros.latest(GNSS_TOPIC, GNSS_TYPE, timeout=3.0, max_age=5.0)

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        fix = await self._fix()
        if int(fix.status.status) < 0:
            raise RuntimeError("the GNSS has no fix")
        return GeoPoint(latitude=float(fix.latitude), longitude=float(fix.longitude)), float(fix.altitude)

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        raise NotImplementedError("the X2 IMUs report no linear velocity")

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        x, y, z = _xyz((await self._imu()).angular_velocity)
        return Vector3(x=math.degrees(x), y=math.degrees(y), z=math.degrees(z))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        x, y, z = _xyz((await self._imu()).linear_acceleration)
        return Vector3(x=x, y=y, z=z)

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the X2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        q = (await self._imu()).orientation
        if not _has_orientation(q):
            raise NotImplementedError(f"the {self.imu} IMU reports rates and acceleration, and no orientation")
        ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def _orientation_supported(self) -> bool:
        # the IMU inside the lidar fills the quaternion with the identity. we can only tell by
        # looking at a message, and say yes when there is none yet, as we always did.
        try:
            return _has_orientation((await self._imu()).orientation)
        except TimeoutError:
            return True

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=False,
            angular_velocity_supported=True,
            orientation_supported=await self._orientation_supported(),
            position_supported=self.gnss,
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
        readings: Dict[str, Any] = {
            "orientation": await self.get_orientation(),
            "angular_velocity": await self.get_angular_velocity(),
            "linear_acceleration": await self.get_linear_acceleration(),
        }
        if self.gnss:
            try:
                pos, alt = await self.get_position()
                readings["position"] = pos
                readings["altitude"] = alt
            except Exception as e:  # noqa: BLE001 - the IMU is still useful without a fix
                readings["gnss_error"] = str(e)
        return readings

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "imu":
            return {"imu": ros.to_plain(await self._imu())}
        if cmd == "gnss":
            return {"gnss": ros.to_plain(await ros.latest(GNSS_TOPIC, GNSS_TYPE, timeout=3.0))}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: imu, gnss")
