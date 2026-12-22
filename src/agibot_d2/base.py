"""Base model for the D2 Max: walking through ``/aima/mc/locomotion/velocity``.

Locomotion is open-loop velocity control, with the same topic and message as the X2's, so this
streams through the X2 base's one velocity stream: 50 Hz until ``stop``. ``move_straight`` and
``spin`` walk at the requested speed for distance / speed seconds.

AgiBot does not promise that the D2 stops when the commands stop. The stream ends with a run of
zero velocities, and so does closing the component, but a module that is killed sends none.
"""

import asyncio
import math
import time
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.base import Base, Vector3
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_x2.base import TOPIC, velocity_stream  # noqa: F401 - TOPIC is what tests and docs name

from . import aimdk

LOGGER = getLogger(__name__)

# AgiBot gives no speed limits for the D2. Its example program walks at 0.2 to 1.0 m/s and turns at
# 0.1 to 1.0 rad/s, and these defaults stay well inside that until a robot has been walked with them.
MAX_FORWARD_M_PER_SEC = 0.5
MAX_LATERAL_M_PER_SEC = 0.4
MAX_ANGULAR_RAD_PER_SEC = 1.0


class D2Base(Base, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-base"

    def __init__(self, name: str):
        super().__init__(name)
        self.max_forward = MAX_FORWARD_M_PER_SEC
        self.max_lateral = MAX_LATERAL_M_PER_SEC
        self.max_angular = MAX_ANGULAR_RAD_PER_SEC
        self.width_m = 0.0
        self.auto_mode = False
        self._move_id = 0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        b = cls(config.name)
        b.reconfigure(config, dependencies)
        return b

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        for key in ("max_forward_m_per_sec", "max_lateral_m_per_sec", "max_angular_degs_per_sec", "width_m"):
            if key in attrs and (isinstance(attrs[key], bool) or not isinstance(attrs[key], (int, float)) or attrs[key] <= 0):
                raise ValueError(f"{key} must be a positive number")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.max_forward = float(attrs.get("max_forward_m_per_sec", MAX_FORWARD_M_PER_SEC))
        self.max_lateral = float(attrs.get("max_lateral_m_per_sec", MAX_LATERAL_M_PER_SEC))
        self.max_angular = math.radians(float(attrs.get("max_angular_degs_per_sec", math.degrees(MAX_ANGULAR_RAD_PER_SEC))))
        self.width_m = float(attrs.get("width_m", 0.0))
        self.auto_mode = bool(attrs.get("auto_mode", False))

    def _clamp(self, forward: float, lateral: float, angular: float) -> Tuple[float, float, float]:
        def c(v: float, lim: float) -> float:
            return max(-lim, min(lim, v))

        return c(forward, self.max_forward), c(lateral, self.max_lateral), c(angular, self.max_angular)

    async def _go(self, forward: float, lateral: float, angular: float) -> None:
        """Start streaming a velocity (m/s, m/s left, rad/s counterclockwise)."""
        if forward or lateral or angular:
            aimdk.check_estop(f"walking with {self.name}")
            await aimdk.require_walk_mode(self.auto_mode, f"walking with {self.name}")
        velocity_stream().set(*self._clamp(forward, lateral, angular))

    async def _for(self, seconds: float, forward: float, lateral: float, angular: float) -> None:
        self._move_id += 1
        my_id = self._move_id
        await self._go(forward, lateral, angular)
        try:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if my_id != self._move_id:
                    raise RuntimeError("move interrupted by stop or a newer command")
                await asyncio.sleep(min(0.05, max(0.0, end - time.monotonic())))
        finally:
            if my_id == self._move_id:
                velocity_stream().set(0.0, 0.0, 0.0)

    async def move_straight(
        self, distance: int, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if distance == 0 or velocity == 0:
            return
        speed = min(abs(velocity) / 1000.0, self.max_forward)
        sign = (1.0 if distance > 0 else -1.0) * (1.0 if velocity > 0 else -1.0)
        await self._for(abs(distance) / 1000.0 / speed, sign * speed, 0.0, 0.0)

    async def spin(
        self, angle: float, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if angle == 0 or velocity == 0:
            return
        speed = min(math.radians(abs(velocity)), self.max_angular)
        sign = (1.0 if angle > 0 else -1.0) * (1.0 if velocity > 0 else -1.0)
        await self._for(math.radians(abs(angle)) / speed, 0.0, 0.0, sign * speed)

    async def set_power(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        self._move_id += 1
        # Viam: +y forward, +x right, +z counterclockwise. AimDK: lateral is positive to the left.
        await self._go(linear.y * self.max_forward, -linear.x * self.max_lateral, angular.z * self.max_angular)

    async def set_velocity(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        self._move_id += 1
        await self._go(linear.y / 1000.0, -linear.x / 1000.0, math.radians(angular.z))

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        self._move_id += 1
        velocity_stream().set(0.0, 0.0, 0.0)

    async def close(self):
        """Stop, and stay long enough for the zero velocities to go out: the robot may not stop without them."""
        if velocity_stream().moving:
            await self.stop()
            await asyncio.sleep(0.15)

    async def is_moving(self) -> bool:
        return velocity_stream().moving

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Base.Properties:
        return Base.Properties(width_meters=self.width_m, turning_radius_meters=0.0, wheel_circumference_meters=0.0)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        raise NotImplementedError(f"unknown command {command.get('command')!r}; the d2 component switches modes and reports status")
