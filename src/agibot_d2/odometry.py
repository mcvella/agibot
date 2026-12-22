"""Movement sensor model for the D2 Max's odometry: how the body moves, worked out from the leg joints.

The robot publishes it on ``/fk_odometry``, in the frame ``odom`` with ``base_link`` as the child.
AgiBot's AimDK does not document the topic.

Linear velocity uses Viam's convention, as ``Base.set_velocity`` does: y forward, x right. That is
what ``g2-movementsensor`` reports and what a service that reads a movement sensor beside a Viam base
expects, so nav-stack's SLAM needs no setting for it. The orientation and the angular velocity are
``base_link``'s (+X forward), which is why the example gives this sensor a frame turned 90 degrees
under the base.

The message's linear velocity is in ``odom``, not in ``base_link`` as a ``nav_msgs/Odometry`` should
have it, as the X2's leg odometry is. Measured on a D2 Max driven at headings of 44, 80 and -84
degrees: the change of the pose's position agreed with the velocity as sent to 0.04 m/s, and with it
taken as ``base_link``'s to 0.8 m/s. Facing 80 degrees left of where ``odom`` began and driving
forward at 0.72 m/s, the robot sent (0.13, 0.72). It is turned into the robot's own axes by the same
message's orientation first.
"""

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
from agibot_x2.odometry import body_velocity

TOPIC = "/fk_odometry"
TYPE = "nav_msgs/msg/Odometry"


def _orientation(msg: Any) -> Orientation:
    q = msg.pose.pose.orientation
    ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
    return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)


def _linear(msg: Any) -> Vector3:
    """The body's velocity in Viam's convention: y forward, x right, z up."""
    # the robot sends it in odom; in base_link it is forward, left, up
    forward, left, up = body_velocity(msg)
    return Vector3(x=-left, y=forward, z=up)


def _angular(msg: Any) -> Vector3:
    w = msg.twist.twist.angular
    return Vector3(x=math.degrees(float(w.x)), y=math.degrees(float(w.y)), z=math.degrees(float(w.z)))


class D2Odometry(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-odometry"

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
        return await ros.latest(TOPIC, TYPE, timeout=2.0, max_age=1.0)

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        raise NotImplementedError('odometry has no place on the globe; {"command": "odometry"} gives its pose')

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        return _linear(await self._odometry())

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        return _angular(await self._odometry())

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        raise NotImplementedError("odometry reports no acceleration")

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the D2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        return _orientation(await self._odometry())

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
        return {"linear_velocity": _linear(msg), "angular_velocity": _angular(msg), "orientation": _orientation(msg)}

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "odometry":
            return {"odometry": ros.to_plain(await self._odometry())}
        raise NotImplementedError(f"unknown command {command.get('command')!r}; supported: odometry")
