"""Movement sensor model for the D2 Max's torso IMU."""

import math
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes

from agibot_g2.kinematics import quat_to_ov
from agibot_x2 import ros
from agibot_x2.movement_sensor import _has_orientation, _xyz

TOPIC = "/aima/hal/imu/torso/state"
TYPE = "sensor_msgs/msg/Imu"


class D2MovementSensor(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-movementsensor"

    def __init__(self, name: str):
        super().__init__(name)

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        pass

    async def _imu(self) -> Any:
        return await ros.latest(TOPIC, TYPE, timeout=2.0, max_age=1.0)

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        raise NotImplementedError("the AimDK for the D2 gives no position")

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        raise NotImplementedError("the IMU reports no linear velocity; the d2-odometry model does")

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        x, y, z = _xyz((await self._imu()).angular_velocity)
        return Vector3(x=math.degrees(x), y=math.degrees(y), z=math.degrees(z))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        x, y, z = _xyz((await self._imu()).linear_acceleration)
        return Vector3(x=x, y=y, z=z)

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the D2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        q = (await self._imu()).orientation
        if not _has_orientation(q):
            raise NotImplementedError("the IMU's messages carry no orientation")
        ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        try:
            orientation = _has_orientation((await self._imu()).orientation)
        except TimeoutError:
            orientation = True
        return MovementSensor.Properties(
            linear_velocity_supported=False,
            angular_velocity_supported=True,
            orientation_supported=orientation,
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
        return {
            "orientation": await self.get_orientation(),
            "angular_velocity": await self.get_angular_velocity(),
            "linear_acceleration": await self.get_linear_acceleration(),
        }

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "imu":
            return {"imu": ros.to_plain(await self._imu())}
        raise NotImplementedError(f"unknown command {command.get('command')!r}; supported: imu")
