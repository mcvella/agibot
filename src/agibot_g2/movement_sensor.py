"""Movement sensor model for the G2: AgiBot's chassis odometry, plus an IMU.

The chassis odometry is the ``odom`` frame in the GDK's TF tree, published even when AgiBot's SLAM
is off. It gives the heading (``get_orientation``) and, by default, the velocities:

* ``linear_velocity``: ``tf`` (the default) from the odometry, falling back to the commanded
  velocity when the odom frame is missing, stale or jumps (a reset); ``commanded``, the twist this
  module's ``g2-base`` last sent to the chassis; or ``none``.
* ``angular_velocity``: ``tf`` (the default) from the odometry, falling back to the IMU's gyro; or
  ``imu``.

The IMU gives the linear acceleration. ``odometry: true`` takes pose and linear velocity from
AgiBot's SLAM (``Slam.get_odom_info``) instead. It logs "Slam odom is null" on every call when
AgiBot's SLAM isn't running, so it is off by default.

Linear velocity uses Viam's convention, as ``Base.set_velocity`` does: y forward, x right.
"""

import math
import time
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes, struct_to_dict

from . import base, gdk, navigation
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

LINEAR_VELOCITY_SOURCES = ("tf", "commanded", "none")
ANGULAR_VELOCITY_SOURCES = ("tf", "imu")
# The robot's pose in AgiBot's odometry is base_link in the TF tree's odom frame.
ODOM_FRAME, BASE_FRAME = "odom", "base_link"
# Linear velocity is the change in that pose over this window.
TF_WINDOW_S = 0.2
# An odom frame older than this has stopped updating.
TF_MAX_AGE_S = 1.0
# Faster than these is the odometry being reset, not the robot moving.
TF_MAX_SPEED_MPS = 2.0
TF_MAX_YAW_RATE_DPS = 180.0


def _planar(transform: Any) -> Tuple[float, float, float]:
    """x, y (m) and yaw (rad) of a GDK Transform."""
    t = gdk.get(transform, "translation")
    return float(gdk.get(t, "x", 0.0)), float(gdk.get(t, "y", 0.0)), navigation.quat_yaw(gdk.get(transform, "rotation"))


def _robot_in_odom(transform: Any) -> Tuple[float, float, float]:
    """The robot's x, y and yaw in odom, from what ``TF.lookup_transform("odom", "base_link")`` returns.

    On G2-Genie that is the odom frame's pose in base_link, the transform the TF tree stores
    (base_link is odom's parent there), not its inverse as the GDK docs describe: a
    counterclockwise turn of the robot turns it clockwise. So invert it.
    """
    tx, ty, yaw = _planar(transform)
    c, s = math.cos(yaw), math.sin(yaw)
    return -(c * tx + s * ty), s * tx - c * ty, -yaw


def tf_odometry() -> Dict[str, float]:
    """The robot's pose in AgiBot's odom frame, and its velocity over the last ``TF_WINDOW_S``.

    Velocity is in the robot's frame (forward and left in m/s, yaw rate in rad/s). Blocks: run it
    in a worker thread. Raises if the frame is missing, stale or jumped.
    """
    tf = gdk.interface("TF")
    now, stamp = tf.lookup_transform_latest(ODOM_FRAME, BASE_FRAME, True)
    stamp = int(stamp)
    age_s = (time.time_ns() - stamp) / 1e9
    if age_s > TF_MAX_AGE_S:
        raise RuntimeError(f"the odom frame is {age_s:.1f} s old")
    before = tf.lookup_transform(ODOM_FRAME, BASE_FRAME, stamp - int(TF_WINDOW_S * 1e9))
    x0, y0, yaw0 = _robot_in_odom(before)
    x1, y1, yaw1 = _robot_in_odom(now)
    turn = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
    heading = yaw0 + turn / 2
    dx, dy = x1 - x0, y1 - y0
    forward = (math.cos(heading) * dx + math.sin(heading) * dy) / TF_WINDOW_S
    left = (-math.sin(heading) * dx + math.cos(heading) * dy) / TF_WINDOW_S
    speed = math.hypot(forward, left)
    if speed > TF_MAX_SPEED_MPS:
        raise RuntimeError(f"the odom frame jumped ({speed:.1f} m/s), so it was probably reset")
    yaw_rate = turn / TF_WINDOW_S
    if abs(math.degrees(yaw_rate)) > TF_MAX_YAW_RATE_DPS:
        raise RuntimeError(f"the odom frame jumped ({math.degrees(yaw_rate):.0f} deg/s), so it was probably reset")
    return {"x": x1, "y": y1, "yaw": yaw1, "timestamp_ns": stamp, "forward": forward, "left": left, "yaw_rate": yaw_rate}


def _heading(yaw: float) -> Orientation:
    """A yaw (rad, counterclockwise) as a Viam orientation: about z, theta in degrees."""
    ox, oy, oz, theta = quat_to_ov((math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
    return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)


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
        self.linear_velocity = "tf"
        self.angular_velocity = "tf"
        # Whether the last read of the odom frame worked, to log when it stops and comes back.
        self._tf_ok: Optional[bool] = None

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
        if not isinstance(attrs.get("odometry", False), bool):
            raise ValueError("odometry must be true or false")
        source = attrs.get("linear_velocity")
        if source is not None and source not in LINEAR_VELOCITY_SOURCES:
            raise ValueError(f"linear_velocity must be one of {list(LINEAR_VELOCITY_SOURCES)}, got {source!r}")
        if attrs.get("odometry") and source is not None:
            raise ValueError("odometry gives the linear velocity; leave out linear_velocity")
        turn = attrs.get("angular_velocity")
        if turn is not None and turn not in ANGULAR_VELOCITY_SOURCES:
            raise ValueError(f"angular_velocity must be one of {list(ANGULAR_VELOCITY_SOURCES)}, got {turn!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.imu = str(attrs.get("imu", "chassis"))
        self.timeout_ms = float(attrs.get("timeout_ms", 1000.0))
        self.odometry = bool(attrs.get("odometry", False))
        # Without a linear velocity, SLAM never sees the robot move forward.
        self.linear_velocity = str(attrs.get("linear_velocity", "tf"))
        # The odometry's heading doesn't drift while parked; the gyro's does, slowly.
        self.angular_velocity = str(attrs.get("angular_velocity", "tf"))
        self._tf_ok = None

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

    def _linear_from_tf(self) -> bool:
        return not self.odometry and self.linear_velocity == "tf"

    async def _tf(self) -> Optional[Dict[str, float]]:
        """AgiBot's chassis odometry (see ``tf_odometry``), or None when the odom frame is missing,
        stale or jumped. Logs when that starts, and when it is back."""
        try:
            odom = await gdk.run(tf_odometry)
        except Exception as e:  # noqa: BLE001 - the callers fall back
            if self._tf_ok is not False:
                instead = []
                if self._linear_from_tf():
                    instead.append("the base's commanded velocity")
                if self.angular_velocity == "tf":
                    instead.append("the IMU's turn rate")
                self.logger.warning(
                    "no odometry from the GDK's odom frame (%s)%s", e, "; using " + " and ".join(instead) if instead else ""
                )
            self._tf_ok = False
            return None
        if self._tf_ok is False:
            self.logger.info("odometry from the GDK's odom frame is back")
        self._tf_ok = True
        return odom

    def _linear_velocity(self, odom: Optional[Dict[str, float]]) -> Tuple[Vector3, str]:
        """The linear velocity and where it came from: tf, or commanded when ``odom`` is None."""
        if self.linear_velocity == "tf" and odom is not None:
            return _viam_velocity(odom["forward"], odom["left"]), "tf"
        return self._commanded(), "commanded"

    async def _angular_velocity(self, odom: Optional[Dict[str, float]]) -> Tuple[Vector3, str]:
        """The angular velocity (deg/s) and where it came from: tf, or imu when ``odom`` is None."""
        if self.angular_velocity == "tf" and odom is not None:
            # The odometry is planar: it only turns about z.
            return Vector3(x=0.0, y=0.0, z=math.degrees(odom["yaw_rate"])), "tf"
        x, y, z = _xyz(gdk.get(await self._imu(), "angular_velocity"))
        if self.imu == "chassis":
            x, y, z = _chassis_imu_to_viam(x, y, z)
        return Vector3(x=math.degrees(x), y=math.degrees(y), z=math.degrees(z)), "imu"

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        if self.odometry:
            twist = _unwrap(gdk.get(await self._odom(), "twist"), "twist")
            return _viam_velocity(*_xyz(gdk.get(twist, "linear")))
        if self.linear_velocity == "none":
            raise NotImplementedError('the IMU measures no linear velocity, and linear_velocity is "none"')
        return self._linear_velocity(await self._tf() if self.linear_velocity == "tf" else None)[0]

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        return (await self._angular_velocity(await self._tf() if self.angular_velocity == "tf" else None))[0]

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
        if self.odometry:
            pose = _unwrap(gdk.get(await self._odom(), "pose"), "pose")
            ox, oy, oz, theta = quat_to_ov(_quat(gdk.get(pose, "orientation")))
            return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)
        # The heading in AgiBot's chassis odometry: no lag and no drift while parked. Raises,
        # rather than falling back, when the odom frame is missing, stale or jumped.
        odom = await self._tf()
        if odom is None:
            raise RuntimeError("no heading: the GDK's odom frame is missing, stale or jumped")
        return _heading(odom["yaw"])

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=self.odometry or self.linear_velocity != "none",
            angular_velocity_supported=True,
            orientation_supported=True,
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
        # One read of the odom frame for both velocities. Its heading stays out of the readings:
        # nav-stack's heading_sensor parses an orientation here before GetOrientation, and takes
        # a theta under 2π as radians.
        odom_tf = await self._tf() if self._linear_from_tf() or self.angular_velocity == "tf" else None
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
        elif self.linear_velocity != "none":
            readings["linear_velocity"], readings["linear_velocity_source"] = self._linear_velocity(odom_tf)
        try:
            readings["angular_velocity"], readings["angular_velocity_source"] = await self._angular_velocity(odom_tf)
            readings["linear_acceleration"] = await self.get_linear_acceleration()
        except Exception as e:  # noqa: BLE001 - the velocities are still useful without the IMU
            if "linear_velocity" not in readings and "angular_velocity" not in readings:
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
        if cmd == "tf_odom":
            # AgiBot's chassis odometry from the TF tree, in the robot's frame (x forward, y left).
            odom = await gdk.run(tf_odometry)
            return {
                "x_m": odom["x"],
                "y_m": odom["y"],
                "yaw_deg": math.degrees(odom["yaw"]),
                "forward_mps": odom["forward"],
                "left_mps": odom["left"],
                "yaw_rate_deg_per_sec": math.degrees(odom["yaw_rate"]),
                "age_s": (time.time_ns() - odom["timestamp_ns"]) / 1e9,
            }
        raise NotImplementedError(f"unknown command {cmd!r}; supported: odom, imu, tf_odom")
