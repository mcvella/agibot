"""Leg model for the D2 Max: one leg's joint angles and kinematics, so the frame system can draw it.

The robot's own controller balances on these joints, so the model only reports. It reads them from
``/aima/hal/joint/d2/state`` and never publishes a joint command.
"""

import math
from typing import Any, ClassVar, Dict, List, Mapping, Optional

from typing_extensions import Self
from viam.components.arm import Arm, JointPositions, KinematicsFileFormat, Pose
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Mesh, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_g2.kinematics import matrix_to_quat, quat_to_ov

from . import aimdk
from .kinematics import LEGS, joint_names, leg_chain, wheel_joint


class D2Leg(Arm, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-leg"

    def __init__(self, name: str):
        super().__init__(name)
        self._set_leg("front_left")

    def _set_leg(self, leg: str) -> None:
        self.leg = leg
        self.chain = leg_chain(leg)
        self.joint_names: List[str] = joint_names(leg)

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        leg = cls(config.name)
        leg.reconfigure(config, dependencies)
        return leg

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        leg = struct_to_dict(config.attributes).get("leg")
        if leg not in LEGS:
            raise ValueError(f"leg must be one of {list(LEGS)}, got {leg!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        self._set_leg(str(struct_to_dict(config.attributes)["leg"]))

    def _refuse(self) -> PermissionError:
        return PermissionError(f"{self.name} only reports: the robot's own controller moves its legs")

    async def _positions_rad(self) -> List[float]:
        states = await aimdk.read_joint_states()
        missing = [n for n in self.joint_names if n not in states]
        if missing:
            raise RuntimeError(f"robot did not report joints {missing}; it reported {sorted(states)}")
        return [states[n]["position"] for n in self.joint_names]

    async def get_joint_positions(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> JointPositions:
        return JointPositions(values=[math.degrees(p) for p in await self._positions_rad()])

    async def get_end_position(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Pose:
        """Where the wheel's axle is, in the robot's own axes: +X forward, +Y left, +Z up from the middle of the body."""
        m = self.chain.forward(await self._positions_rad())
        ox, oy, oz, theta = quat_to_ov(matrix_to_quat(m))
        return Pose(x=m[0][3] * 1000, y=m[1][3] * 1000, z=m[2][3] * 1000, o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_kinematics(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return (KinematicsFileFormat.KINEMATICS_FILE_FORMAT_URDF, self.chain.urdf)

    async def get_3d_models(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, Mesh]:
        return {}

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Arm.Properties:
        return Arm.Properties(support_manual_mode=False, support_cartesian_commands=False)

    async def is_moving(self) -> bool:
        return False

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return None

    async def move_to_position(self, *args, **kwargs):
        raise self._refuse()

    async def move_to_joint_positions(self, *args, **kwargs):
        raise self._refuse()

    async def move_through_joint_positions(self, *args, **kwargs):
        raise self._refuse()

    async def move_through_joint_positions_streamed(self, *args, **kwargs):
        raise self._refuse()

    async def set_manual_mode(self, *args, **kwargs):
        raise self._refuse()

    async def get_manual_mode(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        return False

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "joint_names":
            return {"joint_names": list(self.joint_names), "wheel": wheel_joint(self.leg)}
        if cmd == "joint_states":
            states = await aimdk.read_joint_states()
            return {n: states.get(n, {}) for n in [*self.joint_names, wheel_joint(self.leg)]}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: joint_names, joint_states")
