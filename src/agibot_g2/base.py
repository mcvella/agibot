"""Base model for the G2's wheeled chassis.

``move_straight`` and ``spin`` run relative navigation (``Pnc``) tasks, so they use
odometry and stop where asked. ``set_velocity`` and ``set_power`` drive the chassis
directly with ``Pnc.move_chassis(Twist)`` after ``Pnc.request_chassis_control``; the
twist is re-sent at a fixed rate until ``stop`` or the next command. The chassis keeps
driving at the last twist it received, so a stop must be the last twist that lands.
"""

import asyncio
import math
import time
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.base import Base, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk, navigation

# Wheel track from the Genie Sim G2 URDF (wheels at y = +/-0.218 m).
WIDTH_M = 0.436

# The GDK's own keyboard teleop example (examples/python/move_chassis.py) says
# ``request_chassis_control`` always takes 0 ("接口固定传 0"); Ackermann vs crab steering is
# only a matter of which twist fields are set. Override with ``chassis_control_mode``.
DEFAULT_CONTROL_MODE = 0
# The same example re-sends the twist at 50 Hz.
DEFAULT_VELOCITY_RATE_HZ = 50.0
# How many zero twists a stop sends, one per velocity period.
STOP_REPEATS = 5
# How long to wait for request_chassis_control's task to show up in the task state.
CONTROL_WAIT_S = 0.5
# The velocity loop re-sends the twist every period, so a twist older than this is no longer
# driving the chassis: commanded_twist reports zero.
TWIST_MAX_AGE_S = 1.0

# The twist this process last sent with Pnc.move_chassis and when (time.monotonic()).
# There is one chassis, so it is shared by every G2Base; the movement sensor reads it.
_sent_twist: Tuple[float, float, float] = (0.0, 0.0, 0.0)
_sent_at = 0.0


def commanded_twist() -> Tuple[float, float, float]:
    """The twist last sent to the chassis: (vx, vy) m/s with x forward and y left, wz rad/s.

    Zero if nothing was sent in the last ``TWIST_MAX_AGE_S``. It is what was asked for, so it
    leads the chassis while it speeds up or slows down, and misses moves run by ``Pnc`` tasks.
    """
    if time.monotonic() - _sent_at > TWIST_MAX_AGE_S:
        return (0.0, 0.0, 0.0)
    return _sent_twist


def _record_twist(vx: float, vy: float, wz: float) -> None:
    global _sent_twist, _sent_at
    _sent_twist, _sent_at = (float(vx), float(vy), float(wz)), time.monotonic()


def reset_for_tests() -> None:
    global _sent_twist, _sent_at
    _sent_twist, _sent_at = (0.0, 0.0, 0.0), 0.0


def make_twist(vx: float, vy: float, wz: float) -> Any:
    """An ``agibot_gdk.Twist`` with linear (m/s) and angular (rad/s) velocity in the robot frame."""
    t = gdk.sdk().Twist()
    lin, ang = t.linear, t.angular
    lin.x, lin.y, lin.z = float(vx), float(vy), 0.0
    ang.x, ang.y, ang.z = 0.0, 0.0, float(wz)
    # pybind11 may hand back copies of nested structs, so assign them back.
    t.linear, t.angular = lin, ang
    return t


class G2Base(Base, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-base"

    def __init__(self, name: str):
        super().__init__(name)
        self.move_timeout_s = 60.0
        self.control_mode = DEFAULT_CONTROL_MODE
        self.max_linear_mps = 0.5
        self.max_angular_dps = 60.0
        self.velocity_period_s = 1.0 / DEFAULT_VELOCITY_RATE_HZ
        self._moving = False
        self._move_id = 0
        self._velocity: Optional[tuple] = None
        self._velocity_task: Optional[asyncio.Task] = None
        self._twist_lock = asyncio.Lock()
        self._has_control = False
        # The Pnc task request_chassis_control started; it runs for as long as we hold the chassis.
        self._control_task_id: Optional[int] = None

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        b = cls(config.name)
        b.reconfigure(config, dependencies)
        return b

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.move_timeout_s = float(attrs.get("move_timeout_sec", 60.0))
        self.control_mode = int(attrs.get("chassis_control_mode", DEFAULT_CONTROL_MODE))
        self.max_linear_mps = float(attrs.get("max_linear_mps", 0.5))
        self.max_angular_dps = float(attrs.get("max_angular_deg_per_sec", 60.0))
        self.velocity_period_s = 1.0 / float(attrs.get("velocity_rate_hz", DEFAULT_VELOCITY_RATE_HZ))
        self._has_control = False
        self._control_task_id = None

    # --- direct velocity control ---

    async def _send_twist(self, vx: float, vy: float, wz: float) -> None:
        # One twist in flight at a time, in call order: a cancelled to_thread call still
        # runs, and a stale twist landing after a stop would keep the chassis driving.
        async with self._twist_lock:
            await gdk.run(lambda: gdk.interface("Pnc").move_chassis(make_twist(vx, vy, wz)))
            _record_twist(vx, vy, wz)

    async def _velocity_loop(self) -> None:
        me = asyncio.current_task()
        try:
            while self._velocity_task is me and self._velocity is not None:
                await self._send_twist(*self._velocity)
                await asyncio.sleep(self.velocity_period_s)
        except asyncio.CancelledError:
            raise
        except Exception:
            self.logger.exception("chassis velocity loop failed")
            self._velocity = None

    async def _stop_velocity(self) -> bool:
        """Stop the velocity loop and send zero twists; return True if it was running."""
        task, self._velocity_task = self._velocity_task, None
        was = self._velocity is not None or task is not None
        self._velocity = None
        if task is not None:
            # Let the loop finish its in-flight twist rather than cancel it.
            try:
                await task
            except asyncio.CancelledError:
                pass
        if was:
            for i in range(STOP_REPEATS):
                if i:
                    await asyncio.sleep(self.velocity_period_s)
                await self._send_twist(0.0, 0.0, 0.0)
        return was

    async def _drive(self, vx: float, vy: float, wz: float) -> None:
        self._move_id += 1
        self._moving = False
        from_rest = self._velocity is None
        if from_rest:
            # A new velocity replaces any navigation move in progress. Mid-drive the running
            # task is our own chassis control, which clients like nav-stack-ui re-command
            # every 200 ms, so don't look for one to cancel then.
            await self._cancel_nav()
        if (vx, vy, wz) != self._velocity:
            self.logger.info("chassis twist vx=%.3f m/s vy=%.3f m/s wz=%.1f deg/s", vx, vy, math.degrees(wz))
        if vx == 0 and vy == 0 and wz == 0:
            await self._stop_velocity()
            return
        if from_rest or not self._has_control:
            await self._request_control()
        self._velocity = (vx, vy, wz)
        await self._send_twist(vx, vy, wz)
        if self._velocity_task is None or self._velocity_task.done():
            self._velocity_task = asyncio.create_task(self._velocity_loop())

    async def _request_control(self) -> None:
        """Hold the chassis for twists, unless our control task is still running.

        Chassis control is a Pnc task. The GDK only logs a refused request ("Task is not in
        IDLE, FAIL, SUCCESS or CANCELED state"), so watch for the task it starts.
        """
        before = await navigation.task_state()
        if (
            self._control_task_id is not None
            and before["task_id"] == self._control_task_id
            and before["state"] in navigation.ACTIVE_STATES
        ):
            self._has_control = True
            return
        await gdk.call("Pnc", "request_chassis_control", self.control_mode)
        self._has_control = True
        self._control_task_id = None
        deadline = asyncio.get_running_loop().time() + CONTROL_WAIT_S
        while True:
            st = await navigation.task_state()
            if st["task_id"] is not None and st["task_id"] != before["task_id"]:
                self._control_task_id = st["task_id"]
                return
            if asyncio.get_running_loop().time() >= deadline:
                break
            await asyncio.sleep(0.02)
        self.logger.warning(
            "request_chassis_control(%d) started no Pnc task (current task %s is %s); the chassis may ignore twists",
            self.control_mode,
            before["task_id"],
            before["state_name"],
        )

    async def _cancel_nav(self, include_remote_control: bool = False) -> None:
        # The GDK only cancels a task that is running or paused, and logs an error
        # ("Task is not in RUNNING or PAUSED state") for anything else, so leave
        # starting/canceling tasks alone and never let a failed cancel block a drive or stop.
        # Our chassis control task is left alone too: cancelling it drops the twists that
        # follow (including a stop's zero twists) while the chassis keeps its last
        # velocity, and control can't be requested again until the cancel finishes.
        st = await navigation.task_state()
        if st["state"] not in navigation.CANCELLABLE_STATES or st["task_id"] is None:
            return
        if st["task_id"] == self._control_task_id and not include_remote_control:
            return
        try:
            await gdk.call("Pnc", "cancel_task", int(st["task_id"]))
        except Exception as e:  # noqa: BLE001
            self.logger.debug("cancel_task(%s) failed: %s", st["task_id"], e)

    async def _relative(self, dx: float, dy: float, dyaw: float) -> None:
        await self._stop_velocity()
        # A navigation task takes the chassis out of remote control.
        await self._cancel_nav(include_remote_control=True)
        self._has_control = False
        self._control_task_id = None
        self._move_id += 1
        my_id = self._move_id
        self._moving = True
        try:
            before = await navigation.task_state()
            await navigation.relative_move(dx, dy, dyaw)
            await navigation.wait_for_task(self.move_timeout_s, previous=before, cancelled=lambda: my_id != self._move_id)
        finally:
            if my_id == self._move_id:
                self._moving = False

    async def move_straight(
        self, distance: int, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if distance == 0:
            return
        sign = -1.0 if velocity < 0 else 1.0
        await self._relative(sign * distance / 1000.0, 0.0, 0.0)

    async def spin(
        self, angle: float, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if angle == 0:
            return
        sign = -1.0 if velocity < 0 else 1.0
        await self._relative(0.0, 0.0, sign * math.radians(angle))

    async def set_power(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        """Power (-1..1, y forward, x right) is a fraction of ``max_linear_mps`` and ``max_angular_deg_per_sec``."""

        def clamp(v: float) -> float:
            return max(-1.0, min(1.0, float(v)))

        await self._drive(
            clamp(linear.y) * self.max_linear_mps,
            -clamp(linear.x) * self.max_linear_mps,
            math.radians(clamp(angular.z) * self.max_angular_dps),
        )

    async def set_velocity(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        """Viam convention: ``linear`` in mm/s (y forward, x right), ``angular`` in deg/s (z counterclockwise)."""
        await self._drive(linear.y / 1000.0, -linear.x / 1000.0, math.radians(angular.z))

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        if self._velocity is not None or self._moving:
            self.logger.info("base stop")
        self._move_id += 1
        self._moving = False
        await self._stop_velocity()
        await self._cancel_nav()

    async def is_moving(self) -> bool:
        if self._moving or self._velocity is not None:
            return True
        st = await navigation.task_state()
        return st["task_id"] != self._control_task_id and st["state"] in navigation.ACTIVE_STATES

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Base.Properties:
        return Base.Properties(width_meters=WIDTH_M, turning_radius_meters=0.0, wheel_circumference_meters=0.0)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "task_state":
            return await navigation.task_state()
        if cmd == "gdk_doc":
            name = str(command.get("name", ""))
            search = str(command.get("search", ""))
            chars = int(command.get("chars", 500))  # type: ignore[arg-type]
            limit = int(command.get("limit", 12))  # type: ignore[arg-type]
            return await gdk.run(lambda: gdk.describe_doc(name, search, chars, limit))
        if cmd == "gdk_read":
            # Read-only: only no-argument get_* methods.
            iface, method = str(command.get("interface", "")), str(command.get("method", ""))
            if not method.startswith("get_"):
                raise ValueError("gdk_read only calls get_* methods")
            return {"result": gdk.to_plain(await gdk.call(iface, method))}
        if cmd == "gdk_api":
            return await gdk.run(lambda: gdk.describe_api(str(command.get("match", ""))))
        if cmd == "move":
            dx = float(command.get("x_m", 0.0))  # type: ignore[arg-type]
            dy = float(command.get("y_m", 0.0))  # type: ignore[arg-type]
            dyaw = math.radians(float(command.get("yaw_deg", 0.0)))  # type: ignore[arg-type]
            await self._relative(dx, dy, dyaw)
            return {"ok": True}
        if cmd == "velocity":
            await self._drive(
                float(command.get("x_mps", 0.0)),  # type: ignore[arg-type]
                float(command.get("y_mps", 0.0)),  # type: ignore[arg-type]
                math.radians(float(command.get("yaw_deg_per_sec", 0.0))),  # type: ignore[arg-type]
            )
            return {"ok": True}
        if cmd == "chassis_control":
            mode = int(command.get("mode", self.control_mode))  # type: ignore[arg-type]
            await gdk.call("Pnc", "request_chassis_control", mode)
            self._has_control = True
            return {"ok": True, "mode": mode}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: move, velocity, chassis_control, task_state")

    async def close(self):
        await self._stop_velocity()
