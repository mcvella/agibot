"""Arm models for the G2: the two 7-DoF arms, the 3-DoF head and the 5-DoF body (waist and legs).

All four read joint states from ``Robot.get_joint_states``, move with ``Robot.joint_control_request``
(``RobotBody`` / ``MotionControl`` in older GDKs) and stream trajectories with ``Robot.joint_servo_control``
(see :mod:`servo`). Kinematics come from the Genie Sim G2 URDF, split into one chain per model.
"""

import asyncio
import math
import os
import time
import uuid
from typing import Any, AsyncIterator, ClassVar, Dict, List, Mapping, Optional, Sequence

from google.protobuf import json_format
from typing_extensions import Self
from viam.components.arm import Arm, JointPositions, KinematicsFileFormat, Pose
from viam.errors import NotSupportedError
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import KinematicModel, Mesh, ResourceName
from viam.proto.component.arm import MoveOptions
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk, servo
from .kinematics import GLB_CONTENT_TYPE, Chain, matrix_to_quat, quat_to_ov

LOGGER = getLogger(__name__)

DEFAULT_SPEED_DEGS = 20.0
# The joint acceleration limit the kinematic model gives planners that time a path, such as the
# motion service when it streams a trajectory.
MAX_ACCEL_DEGS_PER_SEC2 = 60.0
# Typed kinematic models (viam KinematicModel JSON), one per URDF in urdf/, made by
# tools/urdf_to_model. They carry the joint speed limits, which a URDF can't.
MODELS_DIR = os.path.join(os.path.dirname(__file__), "models")
DEFAULT_TOLERANCE_DEGS = 1.0
# How far past a URDF limit a target may be before it is refused (then clamped to the limit).
LIMIT_SLACK_RAD = math.radians(1.0)
# Limits the GDK puts on groups of joints together, on top of each joint's own limits: every row
# (a..., b) means sum(a_i * q_i) <= b over the named joints. A JointControlRequest that breaks one
# is refused ("耦合约束违反", coupling constraint violated). Copied from the robot's
# genie_robot_description/scripts/general_coupledbound/Result/default.yaml; the wrist rows are the
# "rokaecrs700" set, which is what the GDK enforced on G2-Genie (Dec 2026), not that file's
# uncommented 1.92 diamond.
_WRIST_BOUNDS = (
    (0.7409, 0.6716, 1.2430),
    (-0.7403, -0.6723, 1.2427),
    (0.5990, -0.8008, 1.3267),
    (-0.7401, 0.6725, 1.2452),
)
COUPLED_BOUNDS = (
    (("idx66_arm_r_joint6", "idx67_arm_r_joint7"), _WRIST_BOUNDS),
    (("idx26_arm_l_joint6", "idx27_arm_l_joint7"), _WRIST_BOUNDS),
    (
        ("idx02_body_joint2", "idx03_body_joint3", "idx04_body_joint4"),
        (
            (0.0220, 0.4490, -0.8933, 0.47),
            (0.0240, 0.4737, 0.8804, 0.4923),
            (0.0073, -0.7246, 0.6892, 1.3822),
            (0.0100, -0.7124, -0.7017, 1.3781),
            (0.0031, 1.0000, 0.0080, 1.5073),
            (0.9940, 0.1093, 0.0000, 2.4851),
            (0.9685, 0.1293, 0.2127, 2.5318),
            (0.9616, 0.1262, -0.2435, 2.5292),
        ),
    ),
    (
        ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"),
        (
            (0.5559, 0.8232, 0.1156, 1.4981),
            (-0.0421, 0.9991, -0.0006, 2.6859),
        ),
    ),
)
COMMAND_PERIOD_S = 0.2
STALL_TIMEOUT_S = 3.0
# Streamed trajectories: how often the joints are checked against the trajectory, and how far they
# may be from where it says before the move fails.
STREAM_CHECK_PERIOD_S = 0.05
STREAM_MAX_LAG_DEGS = 10.0
STREAM_START_TOLERANCE_DEGS = 3.0


class G2JointGroup(Arm, EasyResource, register=False):
    """Shared implementation; subclasses set MODEL and KINEMATICS."""

    MODEL: ClassVar[Any] = "viam:agibot:g2-joint-group"
    KINEMATICS: ClassVar[str] = ""
    READ_ONLY_DEFAULT: ClassVar[bool] = False

    def __init__(self, name: str):
        super().__init__(name)
        self.chain = Chain.load(self.KINEMATICS)
        self.joint_names: List[str] = self.chain.joint_names
        self._models: Optional[Dict[str, Mesh]] = None
        self._kinematic_model: Optional[KinematicModel] = None
        self._model_path: Optional[str] = None
        self.speed_degs = DEFAULT_SPEED_DEGS
        self.tolerance_degs = DEFAULT_TOLERANCE_DEGS
        self.move_timeout_s = 30.0
        self.read_only = self.READ_ONLY_DEFAULT
        self._moving = False
        self._move_id = 0
        self._track: Optional[servo.Track] = None
        self._move_lock = asyncio.Lock()

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        arm = cls(config.name)
        arm.reconfigure(config, dependencies)
        return arm

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        if "model_path" in attrs and not isinstance(attrs["model_path"], str):
            raise ValueError("model_path must be a string")
        if "joint_names" in attrs and not isinstance(attrs["joint_names"], list):
            raise ValueError("joint_names must be a list of strings")
        for key in ("speed_degs_per_sec", "tolerance_degs", "move_timeout_sec"):
            if key in attrs and (not isinstance(attrs[key], (int, float)) or attrs[key] <= 0):
                raise ValueError(f"{key} must be a positive number")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self._model_path = attrs.get("model_path") or None
        self.chain = Chain.load(self._model_path or self.KINEMATICS)
        self._models = None
        self._kinematic_model = None
        self.joint_names = [str(n) for n in attrs.get("joint_names") or self.chain.joint_names]
        if len(self.joint_names) != len(self.chain.movable):
            raise ValueError(f"joint_names has {len(self.joint_names)} joints; the kinematics have {len(self.chain.movable)}")
        self.speed_degs = float(attrs.get("speed_degs_per_sec", DEFAULT_SPEED_DEGS))
        self.tolerance_degs = float(attrs.get("tolerance_degs", DEFAULT_TOLERANCE_DEGS))
        self.move_timeout_s = float(attrs.get("move_timeout_sec", 30.0))
        self.read_only = bool(attrs.get("read_only", self.READ_ONLY_DEFAULT))

    # --- state ---

    async def _positions_rad(self) -> List[float]:
        states = await gdk.read_joint_states()
        missing = [n for n in self.joint_names if n not in states]
        if missing:
            raise RuntimeError(f"robot did not report joints {missing}; it reported {sorted(states)}")
        return [states[n]["position"] for n in self.joint_names]

    async def get_joint_positions(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> JointPositions:
        return JointPositions(values=[math.degrees(p) for p in await self._positions_rad()])

    async def get_end_position(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Pose:
        m = self.chain.forward(await self._positions_rad())
        ox, oy, oz, theta = quat_to_ov(matrix_to_quat(m))
        return Pose(x=m[0][3] * 1000, y=m[1][3] * 1000, z=m[2][3] * 1000, o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def is_moving(self) -> bool:
        return self._moving

    async def get_kinematics(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return (KinematicsFileFormat.KINEMATICS_FILE_FORMAT_URDF, self.chain.urdf)

    async def get_kinematic_model(
        self,
        *,
        include_collision_meshes: bool = False,
        include_visual_meshes: bool = False,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> KinematicModel:
        """The chain as a typed model, with every joint limited to speed_degs_per_sec and MAX_ACCEL_DEGS_PER_SEC2."""
        if self._model_path:
            # A custom URDF has no typed model beside it; clients read the URDF from get_kinematics.
            raise NotSupportedError("a custom model_path is served only as a URDF")
        if self._kinematic_model is None:
            name = os.path.splitext(os.path.basename(self.KINEMATICS))[0]
            with open(os.path.join(MODELS_DIR, name + ".json")) as f:
                model = json_format.Parse(f.read(), KinematicModel())
            for joint in model.joints:
                if not joint.HasField("mimic"):
                    joint.limits.max_velocity = self.speed_degs
                    joint.limits.max_acceleration = MAX_ACCEL_DEGS_PER_SEC2
            self._kinematic_model = model
        return self._kinematic_model

    async def get_3d_models(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, Mesh]:
        # One GLB per link, keyed by link name, which is how Viam's viewer matches them to colliders.
        if self._models is None:
            self._models = {name: Mesh(content_type=GLB_CONTENT_TYPE, mesh=data) for name, data in self.chain.models().items()}
        return self._models

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Arm.Properties:
        return Arm.Properties(support_manual_mode=False, support_cartesian_commands=False)

    async def set_manual_mode(self, enabled: bool, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        raise NotImplementedError("the G2 has no software manual (teach) mode in the GDK")

    async def get_manual_mode(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        return False

    # --- motion ---

    def _check_limits(self, targets_rad: Sequence[float]) -> List[float]:
        """Targets clamped to the URDF limits; a target more than LIMIT_SLACK_RAD past a limit is an error.

        The robot can rest a hair past a limit (joint 6 reads 1.012312 against 1.0123), and the
        motion service plans from where the joints are, so targets at the limit must not fail.
        """
        out = []
        for name, joint, value in zip(self.joint_names, self.chain.movable, targets_rad):
            if joint.lower is not None and joint.upper is not None:
                if not (joint.lower - LIMIT_SLACK_RAD <= value <= joint.upper + LIMIT_SLACK_RAD):
                    raise ValueError(
                        f"{name} target {math.degrees(value):.2f}° is outside "
                        f"[{math.degrees(joint.lower):.2f}°, {math.degrees(joint.upper):.2f}°]"
                    )
                value = min(max(value, joint.lower), joint.upper)
            out.append(float(value))
        self._check_coupled(out)
        return out

    def _check_coupled(self, targets_rad: Sequence[float]) -> None:
        """Refuse targets the GDK would refuse for breaking a COUPLED_BOUNDS row, with a readable error."""
        by_name = dict(zip(self.joint_names, targets_rad))
        for names, rows in COUPLED_BOUNDS:
            if not all(n in by_name for n in names):
                continue
            q = [by_name[n] for n in names]
            for row in rows:
                total = sum(a * v for a, v in zip(row[:-1], q))
                if total > row[-1]:
                    shown = ", ".join(f"{n}={math.degrees(v):.2f}°" for n, v in zip(names, q))
                    raise ValueError(
                        f"target {shown} breaks the GDK's coupled joint limit "
                        f"({' + '.join(f'{a}*q{i}' for i, a in enumerate(row[:-1]))} = {total:.4f} > {row[-1]})"
                    )

    def _request(self, targets_rad: Sequence[float], speeds_rad: Sequence[float]) -> Any:
        req = gdk.sdk().JointControlReq()
        if hasattr(req, "uuid"):  # older GDKs only; the current JointControlReq has no uuid
            req.uuid = str(uuid.uuid4())
        req.life_time = max(1.0, COMMAND_PERIOD_S * 5)
        req.joint_names = list(self.joint_names)
        req.joint_positions = [float(v) for v in targets_rad]
        req.joint_velocities = [float(v) for v in speeds_rad]
        return req

    async def _send(self, targets_rad: Sequence[float], speeds_rad: Sequence[float]) -> None:
        req = self._request(targets_rad, speeds_rad)
        result = await gdk.call(gdk.motion_interface(), "joint_control_request", req)
        if isinstance(result, int) and result != 0:
            raise RuntimeError(f"joint_control_request failed ({result})")

    def _speeds(self, options: Optional[MoveOptions]) -> List[float]:
        speed = self.speed_degs
        per_joint: Optional[List[float]] = None
        if options is not None:
            if len(options.max_vel_degs_per_sec_joints) == len(self.joint_names):
                per_joint = list(options.max_vel_degs_per_sec_joints)
            elif options.HasField("max_vel_degs_per_sec") and options.max_vel_degs_per_sec > 0:
                speed = options.max_vel_degs_per_sec
        return [math.radians(v) for v in (per_joint or [speed] * len(self.joint_names))]

    async def _move_to(self, targets_rad: List[float], speeds_rad: List[float]) -> None:
        if self.read_only:
            raise PermissionError(f"{self.name} is read_only")
        if len(targets_rad) != len(self.joint_names):
            raise ValueError(f"expected {len(self.joint_names)} joint positions, got {len(targets_rad)}")
        targets_rad = self._check_limits(targets_rad)
        self._move_id += 1
        my_id = self._move_id
        tol = math.radians(self.tolerance_degs)
        self._moving = True
        try:
            start = time.monotonic()
            best_err = math.inf
            best_at = start
            while True:
                if my_id != self._move_id:
                    raise RuntimeError("move interrupted by stop or a newer move")
                await self._send(targets_rad, speeds_rad)
                await asyncio.sleep(COMMAND_PERIOD_S)
                current = await self._positions_rad()
                err = max(abs(c - t) for c, t in zip(current, targets_rad))
                now = time.monotonic()
                if err <= tol:
                    return
                if err < best_err - 1e-3:
                    best_err, best_at = err, now
                if now - best_at > STALL_TIMEOUT_S:
                    raise RuntimeError(
                        f"{self.name} stopped {math.degrees(err):.1f}° from its target; "
                        "check the motion control mode and errors with the g2 component's status command"
                    )
                if now - start > self.move_timeout_s:
                    raise TimeoutError(f"{self.name} did not reach its target in {self.move_timeout_s:.0f}s")
        finally:
            if my_id == self._move_id:
                self._moving = False

    async def move_to_joint_positions(
        self, positions: JointPositions, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        targets = [math.radians(v) for v in positions.values]
        async with self._move_lock:
            await self._move_to(targets, self._speeds(None))

    async def move_through_joint_positions(
        self,
        positions: List[JointPositions],
        options: Optional[MoveOptions] = None,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        speeds = self._speeds(options)
        async with self._move_lock:
            for p in positions:
                await self._move_to([math.radians(v) for v in p.values], speeds)

    async def move_through_joint_positions_streamed(
        self,
        batches: AsyncIterator[List[Arm.TrajectoryPoint]],
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> AsyncIterator[Arm.TrajectoryUpdate]:
        """Follow a timed trajectory as its batches arrive.

        The joints are servoed along the trajectory at the GDK's servo rate, together with any other
        G2 joint group streaming at the same time, so they move without stopping at waypoints. The
        move fails if the joints fall STREAM_MAX_LAG_DEGS behind, and it ends once the stream has
        ended, its last point's time has passed and the joints are within tolerance of that point.
        One update is yielded per batch. Raises NotSupportedError if the GDK has no servo control.
        """
        if self.read_only:
            raise PermissionError(f"{self.name} is read_only")
        if not servo.supported():
            raise NotSupportedError("streamed moves need Robot.joint_servo_control, which this GDK lacks")
        n = len(self.joint_names)
        points: servo.Points = []
        events: asyncio.Queue = asyncio.Queue()
        ended = asyncio.Event()
        arrived = asyncio.Event()

        async def read() -> None:
            try:
                async for batch in batches:
                    for p in batch:
                        if len(p.positions) != n:
                            raise ValueError(f"expected {n} joint positions per point, got {len(p.positions)}")
                        t = p.time.total_seconds()
                        if points and t <= points[-1][0]:
                            raise ValueError("trajectory point times must strictly increase")
                        if not points and t != 0:
                            raise ValueError("first trajectory point must have time zero")
                        points.append((t, self._check_limits([math.radians(v) for v in p.positions])))
                    arrived.set()
                    await events.put(("ack", None))
                ended.set()
                arrived.set()
            except Exception as e:  # noqa: BLE001 - handed to the caller below
                await events.put(("error", e))

        async with self._move_lock:
            self._move_id += 1
            my_id = self._move_id
            self._moving = True
            reader = asyncio.create_task(read())
            follower = asyncio.create_task(self._follow(points, ended, arrived, my_id, events))
            acked = False
            ok = False
            try:
                while True:
                    kind, err = await events.get()
                    if kind == "ack":
                        acked = True
                        yield Arm.TrajectoryUpdate()
                    elif kind == "error":
                        raise err
                    else:
                        break
                if not acked:
                    yield Arm.TrajectoryUpdate()
                ok = True
            finally:
                for task in (reader, follower):
                    task.cancel()
                await asyncio.gather(reader, follower, return_exceptions=True)
                if my_id == self._move_id:
                    self._moving = False
                    if not ok:
                        try:
                            current = await self._positions_rad()
                            await gdk.run(lambda: servo.send(self.joint_names, current))
                        except Exception as e:  # noqa: BLE001
                            LOGGER.warning("%s: could not hold after a failed streamed move: %s", self.name, e)

    async def _follow(
        self,
        points: servo.Points,
        ended: asyncio.Event,
        arrived: asyncio.Event,
        my_id: int,
        events: asyncio.Queue,
    ) -> None:
        track: Optional[servo.Track] = None
        try:
            await arrived.wait()
            if not points:
                await events.put(("done", None))
                return
            current = await self._positions_rad()
            off = max(abs(c - s) for c, s in zip(current, points[0][1]))
            if off > math.radians(STREAM_START_TOLERANCE_DEGS):
                raise ValueError(
                    f"{self.name} is {math.degrees(off):.1f}° from the trajectory's first point; "
                    f"it must start within {STREAM_START_TOLERANCE_DEGS}°"
                )
            track = servo.Track(self.joint_names, points)
            self._track = track
            servo.LOOP.add(track)
            tol = math.radians(self.tolerance_degs)
            while True:
                await asyncio.sleep(STREAM_CHECK_PERIOD_S)
                if my_id != self._move_id:
                    raise RuntimeError("move interrupted by stop or a newer move")
                if track.error is not None:
                    raise RuntimeError(f"{self.name}: joint servo control failed: {track.error}") from track.error
                current = await self._positions_rad()
                t = track.elapsed()
                if ended.is_set() and t >= points[-1][0]:
                    err = max(abs(c - g) for c, g in zip(current, points[-1][1]))
                    if err <= tol:
                        break
                    if t - points[-1][0] > STALL_TIMEOUT_S:
                        raise RuntimeError(f"{self.name} stopped {math.degrees(err):.1f}° from the end of its trajectory")
                    continue
                lag = max(abs(c - e) for c, e in zip(current, servo.interpolate(points, t)))
                if lag > math.radians(STREAM_MAX_LAG_DEGS):
                    raise RuntimeError(
                        f"{self.name} fell {math.degrees(lag):.1f}° behind its trajectory; "
                        "check the motion control mode and errors with the g2 component's status command"
                    )
            await events.put(("done", None))
        except Exception as e:  # noqa: BLE001 - handed to the caller
            await events.put(("error", e))
        finally:
            if track is not None:
                servo.LOOP.remove(track)
                if self._track is track:
                    self._track = None

    async def move_to_position(self, pose: Pose, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        raise NotImplementedError(
            "cartesian moves are not supported directly; use the motion service, which plans with this arm's kinematics"
        )

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        was_moving = self._moving
        self._move_id += 1
        self._moving = False
        # A streamed move's servo target is one servo period ahead, so ending it is a stop.
        if self._track is not None:
            servo.LOOP.remove(self._track)
            return
        # Only a move in progress needs stopping. A hold at the current position is a zero-length
        # trajectory the GDK rejects ("filter positions size must be larger than 1"), and viam-server
        # calls stop on every arm when the module shuts down.
        if self.read_only or not was_moving:
            return
        # Hold where we are now.
        current = await self._positions_rad()
        await self._send(current, [0.0] * len(current))

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "joint_names":
            return {"joint_names": list(self.joint_names)}
        if cmd == "joint_states":
            states = await gdk.read_joint_states()
            return {n: states.get(n, {}) for n in self.joint_names}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: joint_names, joint_states")


class G2LeftArm(G2JointGroup):
    MODEL = "viam:agibot:g2-left-arm"
    KINEMATICS = "g2_left_arm.urdf"


class G2RightArm(G2JointGroup):
    MODEL = "viam:agibot:g2-right-arm"
    KINEMATICS = "g2_right_arm.urdf"


class G2Head(G2JointGroup):
    MODEL = "viam:agibot:g2-head"
    KINEMATICS = "g2_head.urdf"


class G2Body(G2JointGroup):
    MODEL = "viam:agibot:g2-body"
    KINEMATICS = "g2_body.urdf"
