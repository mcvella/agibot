"""Movement sensor model for the X2's leg odometry: how fast the pelvis moves and turns, from the joints."""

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

from . import ros

TOPIC = "/aima/mc/leg_odometry"
TYPE = "nav_msgs/msg/Odometry"


def body_velocity(msg: Any) -> Tuple[float, float, float]:
    """The linear velocity of the message in the axes of the pelvis, +X forward.

    The message gives it in leg_odom, the frame its pose is in, and not in its child frame as a
    nav_msgs Odometry should: walking forward after a half turn reads as negative x. We turn it by
    the inverse of the pose's orientation, so forward is +X whichever way the robot faces.
    """
    v = msg.twist.twist.linear
    q = msg.pose.pose.orientation
    w, x, y, z = float(q.w), -float(q.x), -float(q.y), -float(q.z)
    vx, vy, vz = float(v.x), float(v.y), float(v.z)
    # v + 2w(u x v) + 2u x (u x v), with u the vector part of the inverse quaternion
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    return (
        vx + 2.0 * (w * cx + y * cz - z * cy),
        vy + 2.0 * (w * cy + z * cx - x * cz),
        vz + 2.0 * (w * cz + x * cy - y * cx),
    )


class X2LegOdometry(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-leg-odometry"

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

    async def _odometry(self) -> Any:
        # motion control sends this at about 170 Hz, so a message a second old means it has stopped
        return await ros.latest(TOPIC, TYPE, timeout=2.0, max_age=1.0)

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        raise NotImplementedError('leg odometry has no place on the globe; {"command": "odometry"} gives its pose')

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        x, y, z = body_velocity(await self._odometry())
        return Vector3(x=x, y=y, z=z)

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        w = (await self._odometry()).twist.twist.angular
        return Vector3(x=math.degrees(float(w.x)), y=math.degrees(float(w.y)), z=math.degrees(float(w.z)))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        raise NotImplementedError("leg odometry reports no acceleration")

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the X2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        q = (await self._odometry()).pose.pose.orientation
        ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=True,
            angular_velocity_supported=True,
            orientation_supported=True,
            position_supported=False,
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
        # one message for all three, so they belong to the same instant
        msg = await self._odometry()
        w, q = msg.twist.twist.angular, msg.pose.pose.orientation
        ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
        x, y, z = body_velocity(msg)
        return {
            "linear_velocity": Vector3(x=x, y=y, z=z),
            "angular_velocity": Vector3(x=math.degrees(float(w.x)), y=math.degrees(float(w.y)), z=math.degrees(float(w.z))),
            "orientation": Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta),
        }

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "odometry":
            return {"odometry": ros.to_plain(await self._odometry())}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: odometry")
