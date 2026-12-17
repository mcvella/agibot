"""Gripper models for the G2's end effectors, through ``Robot.move_end_effector_joint``
(``RobotBody.direct_move`` in older GDKs)."""

import asyncio
import json
import math
import time
from typing import Any, ClassVar, Dict, List, Mapping, Optional

from typing_extensions import Self
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import KinematicsFileFormat, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk

LOGGER = getLogger(__name__)

# The omnipicker's joint runs from -pi/4 rad (open) to 0 (closed); the GDK rejects anything
# outside it (its config/mc_impl_config.json, end_effector.omnipicker). Viam positions are 0
# (open) to 1 (closed) and map onto it linearly.
OMNIPICKER_OPEN_RAD = -0.7853981633974483
OMNIPICKER_CLOSED_RAD = 0.0


def omnipicker_joint(position: float) -> float:
    """The omnipicker joint target (rad) for a 0 (open) .. 1 (closed) position."""
    p = min(1.0, max(0.0, float(position)))
    return OMNIPICKER_OPEN_RAD + p * (OMNIPICKER_CLOSED_RAD - OMNIPICKER_OPEN_RAD)


# Kinematics: one input, the omnipicker joint in radians. The finger joint is a branch off the base
# so the output frame (tcp, at the gripper frame origin) doesn't move as the gripper opens and closes.
OMNIPICKER_SVA = json.dumps(
    {
        "name": "g2-omnipicker",
        "kinematic_param_type": "SVA",
        "output_frames": ["tcp"],
        "links": [
            {"id": "base", "parent": "world", "translation": {"x": 0, "y": 0, "z": 0}},
            {"id": "finger", "parent": "finger_joint", "translation": {"x": 0, "y": 0, "z": 0}},
            {"id": "tcp", "parent": "base", "translation": {"x": 0, "y": 0, "z": 0}},
        ],
        "joints": [
            {
                "id": "finger_joint",
                "type": "revolute",
                "parent": "base",
                "axis": {"x": 1, "y": 0, "z": 0},
                "min": math.degrees(OMNIPICKER_OPEN_RAD),
                "max": math.degrees(OMNIPICKER_CLOSED_RAD),
            }
        ],
    }
).encode()


# Last command sent for each side. direct_move takes both sides in one call, so a
# command for one side repeats the other side's last command instead of leaving it out.
_last_command: Dict[str, Dict[str, float]] = {}

# The controller drops an end-effector command that arrives while the other hand is still moving, so a
# move holds this until it settles.
# ponytail: both hands move one after the other; per-side locks once the GDK takes concurrent end-effector commands.
_motion_lock = asyncio.Lock()


def _failed(result: Any) -> bool:
    """A GDK result that reports failure: False, or a non-zero int code."""
    return result is False if isinstance(result, bool) else isinstance(result, int) and result != 0


def _action(position: float, velocity: float, effort: float) -> Dict[str, float]:
    return {
        "joint_position": float(position),
        "joint_velocity": float(velocity),
        "joint_effort": float(effort),
        "motor_position": float(position),
        "motor_velocity": float(velocity),
        "motor_current": 0.0,
        "error_code": 0,
    }


class G2Gripper(Gripper, EasyResource, register=False):
    MODEL: ClassVar[Any] = "viam:agibot:g2-gripper"
    SIDE: ClassVar[str] = ""

    def __init__(self, name: str):
        super().__init__(name)
        self.open_position = 0.0
        self.closed_position = 1.0
        self.velocity = 0.2
        self.effort = 0.0
        self.holding_effort = 5.0
        self.closed_tolerance = 0.03
        self.settle_s = 3.0
        self._moving = False
        self._move_id = 0  # bumped by every move and stop; a move ends once it is no longer current
        self._warned_set_position = False

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        g = cls(config.name)
        g.reconfigure(config, dependencies)
        return g

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        for key in ("open_position", "closed_position"):
            if key in attrs and not (isinstance(attrs[key], (int, float)) and 0.0 <= attrs[key] <= 1.0):
                raise ValueError(f"{key} must be between 0 and 1")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.open_position = float(attrs.get("open_position", 0.0))
        self.closed_position = float(attrs.get("closed_position", 1.0))
        self.velocity = float(attrs.get("velocity", 0.2))
        self.effort = float(attrs.get("effort", 0.0))
        self.holding_effort = float(attrs.get("holding_effort", 5.0))
        self.closed_tolerance = float(attrs.get("closed_tolerance", 0.03))
        self.settle_s = float(attrs.get("settle_sec", 3.0))

    async def _end_state(self) -> Any:
        state = await gdk.end_state()
        return gdk.get(state, f"{self.SIDE}_end_state")

    async def _joints(self) -> List[Any]:
        return list(gdk.get(await self._end_state(), "end_states") or [])

    async def set_position(self, position: float) -> None:
        position = min(1.0, max(0.0, float(position)))
        if gdk.body_interface() == "Robot":
            # Current GDKs: one position per hand for the omnipicker, group left_tool / right_tool.
            target = omnipicker_joint(position)
            result = await gdk.call("Robot", "move_end_effector_joint", [target], [float(self.velocity)], f"{self.SIDE}_tool")
            if _failed(result):
                raise RuntimeError(f"move_end_effector_joint failed ({result})")
            return
        _last_command[self.SIDE] = _action(position, self.velocity, self.effort)
        action = {f"{side}_ee_state": cmd for side, cmd in _last_command.items()}
        result = await gdk.call("RobotBody", "direct_move", "gripper", action)
        if _failed(result):
            raise RuntimeError(f"direct_move failed ({result})")

    async def _settle(self, move_id: int) -> None:
        """Wait until the gripper stops moving (or settle_sec passes, or a newer move or stop
        replaces this one). The GDK reports no gripper velocity, so this watches the position
        stop changing."""
        deadline = time.monotonic() + self.settle_s
        await asyncio.sleep(0.3)
        last: Optional[List[float]] = None
        while time.monotonic() < deadline and move_id == self._move_id:
            positions = [float(gdk.get(j, "position", 0.0) or 0.0) for j in await self._joints()]
            if last is not None and positions and all(abs(a - b) < 0.005 for a, b in zip(positions, last)):
                return
            last = positions
            await asyncio.sleep(0.15)

    async def _move(self, position: float) -> None:
        self._move_id += 1
        move_id = self._move_id
        self._moving = True
        try:
            async with _motion_lock:
                if move_id == self._move_id:  # a newer move or stop replaced this one while it waited
                    await self.set_position(position)
                    await self._settle(move_id)
        finally:
            if move_id == self._move_id:
                self._moving = False

    async def open(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        await self._move(self.open_position)

    async def grab(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        await self._move(self.closed_position)
        return (await self.is_holding_something()).is_holding_something

    async def is_holding_something(self, *, extra: Optional[Dict[str, Any]] = None, **kwargs) -> Gripper.HoldingStatus:
        # Closing on nothing also pushes the effort up (about 22 on the omnipicker, against
        # about 1 when open), so the gripper is holding something when it pushes hard but
        # stopped short of closed.
        joints = await self._joints()
        efforts = [abs(float(gdk.get(j, "effort", 0.0) or 0.0)) for j in joints]
        positions = [float(gdk.get(j, "position", 0.0) or 0.0) for j in joints]
        effort = max(efforts) if efforts else 0.0
        closed = omnipicker_joint(self.closed_position) if gdk.body_interface() == "Robot" else self.closed_position
        short = bool(positions) and any(abs(p - closed) > self.closed_tolerance for p in positions)
        holding = effort >= self.holding_effort and short
        return Gripper.HoldingStatus(is_holding_something=holding, meta={"effort": effort, "position": positions[0] if positions else 0.0})

    async def set_percent_open(
        self, percent_open: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        """0.0 = closed_position (where grab goes), 1.0 = open_position (where open goes)."""
        if not 0.0 <= percent_open <= 1.0:
            raise ValueError("percent_open must be between 0 (closed) and 1 (open)")
        await self._move(self.closed_position + percent_open * (self.open_position - self.closed_position))

    async def get_percent_open(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        rad = await self._joint_rad()
        position = (rad - OMNIPICKER_OPEN_RAD) / (OMNIPICKER_CLOSED_RAD - OMNIPICKER_OPEN_RAD)
        span = self.open_position - self.closed_position
        if span == 0:
            return 1.0
        return min(1.0, max(0.0, (position - self.closed_position) / span))

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Gripper.Properties:
        return Gripper.Properties(percent_open_supported=True)

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        self._move_id += 1
        self._moving = False

    async def is_moving(self) -> bool:
        return self._moving

    async def get_kinematics(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return (KinematicsFileFormat.KINEMATICS_FILE_FORMAT_SVA, OMNIPICKER_SVA)

    async def _joint_rad(self) -> float:
        """The omnipicker joint (rad, OMNIPICKER_OPEN_RAD open .. 0 closed)."""
        joints = await self._joints()
        if not joints:
            raise RuntimeError(f"no {self.SIDE} end effector state from the GDK")
        position = float(gdk.get(joints[0], "position", 0.0) or 0.0)
        if gdk.body_interface() != "Robot":
            # older GDKs report the 0 (open) .. 1 (closed) command scale
            position = omnipicker_joint(position)
        return min(OMNIPICKER_CLOSED_RAD, max(OMNIPICKER_OPEN_RAD, position))

    async def get_current_inputs(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> List[float]:
        return [await self._joint_rad()]

    async def go_to_inputs(self, values: List[float], *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        if len(values) != 1:
            raise ValueError(f"the G2 gripper has 1 input (omnipicker joint, rad), got {len(values)}")
        rad = min(OMNIPICKER_CLOSED_RAD, max(OMNIPICKER_OPEN_RAD, float(values[0])))
        await self._move((rad - OMNIPICKER_OPEN_RAD) / (OMNIPICKER_CLOSED_RAD - OMNIPICKER_OPEN_RAD))

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "set_position":
            if not self._warned_set_position:
                self._warned_set_position = True
                LOGGER.warning(
                    "%s: the set_position DoCommand is deprecated; use SetPercentOpen, whose scale is reversed "
                    "(set_position: 0 = open, 1 = closed; SetPercentOpen: 0 = closed, 1 = open)",
                    self.name,
                )
            await self._move(float(command["position"]))  # type: ignore[arg-type]
            return {"ok": True}
        if cmd == "state":
            return {"state": gdk.to_plain(await self._end_state())}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: set_position, state")


class G2LeftGripper(G2Gripper):
    MODEL = "viam:agibot:g2-left-gripper"
    SIDE = "left"


class G2RightGripper(G2Gripper):
    MODEL = "viam:agibot:g2-right-gripper"
    SIDE = "right"
