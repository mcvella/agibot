"""An in-memory stand-in for ``agibot_gdk``, shaped like the GDK's documented Python API."""

import enum
import math
import struct
import time
from types import SimpleNamespace

ARM_L = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
ARM_R = [f"idx6{i}_arm_r_joint{i}" for i in range(1, 8)]
HEAD = [f"idx1{i}_head_joint{i}" for i in range(1, 4)]
BODY = [f"idx0{i}_body_joint{i}" for i in range(1, 6)]


class CameraType(enum.Enum):
    kHeadCenterFisheye = 0
    kHeadLeftFisheye = 1
    kHeadRightFisheye = 2
    kHeadStereoLeft = 3
    kHeadStereoRight = 4
    kHandLeftColor = 5
    kHandRightColor = 6
    kHeadColor = 7
    kHeadDepth = 8


class LidarType(enum.Enum):
    kLidarChest = 0
    kLidarFront = 1
    kLidarBack = 2


class ImuType(enum.Enum):
    kImuChest = 0
    kImuFront = 1
    kImuBack = 2
    kImuChassis = 3


class JointControlReq:
    # Like the current GDK's pybind class: a fixed set of fields, no uuid.
    __slots__ = ("life_time", "joint_names", "joint_positions", "joint_velocities", "detail")

    def __init__(self):
        self.detail = ""
        self.life_time = 0.0
        self.joint_names = []
        self.joint_positions = []
        self.joint_velocities = []


class JointServoControlReq:
    __slots__ = ("control_period", "joint_names", "joint_positions", "joint_velocities")

    def __init__(self):
        self.control_period = 0.0
        self.joint_names = []
        self.joint_positions = []
        self.joint_velocities = []


class Impedance:
    def __init__(self, kp=0.0, ki=0.0, kv=0.0):
        self.kp = kp
        self.ki = ki
        self.kv = kv


def _xyz(**kw):
    return SimpleNamespace(x=0.0, y=0.0, z=0.0, **kw)


class Twist:
    def __init__(self):
        self.linear = _xyz()
        self.angular = _xyz()


class NaviReq:
    def __init__(self):
        self.target = SimpleNamespace(position=_xyz(), orientation=_xyz(w=1.0))
        self.timestamp_ns = 0


class World:
    """Shared robot state for all fake interfaces."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.joints = {n: 0.0 for n in ARM_L + ARM_R + HEAD + BODY}
        self.joint_requests = []
        self.servo_requests = []
        self.cleared = []
        self.direct_moves = []
        self.ee_moves = []
        self.gripper_effort = 0.0
        self.gripper_position = -0.4
        self.images = {}
        self.cloud = None
        self.odom = None
        # AgiBot's chassis odometry in the TF tree: t (s) -> (x, y, yaw) of base_link in odom.
        # None: no odom frame. tf_lag_s: how old its latest transform is.
        self.odom_path = None
        self.tf_lag_s = 0.0
        self.pnc_requests = []
        self.twists = []
        self.ignored_twists = []
        self.control_task_id = None
        self.chassis_control = []
        self.task = {"task_id": 0, "state": 0, "message": ""}
        self.task_polls_until_done = 2
        self.stuck_joint = None
        # Robot-wide motion control mode (1 position, 2 Cartesian impedance, 3 joint impedance) and
        # the arms' joint stiffness, left arm joints 1..7 then right, as G2-Genie reports them.
        self.control_mode = 1
        self.uss_fault = 0
        self.kp = [400.0, 400.0, 400.0, 500.0, 200.0, 200.0, 200.0] * 2


WORLD = World()


class RobotBody:
    def get_chassis_power_state(self):
        battery = {
            "battery_output_voltage": 49.5,
            "battery_output_current": 2.0,
            "battery_soc": 72.0,
            "battery_soh": 98,
            "battery_charging_status": 1,
            "battery_charging_current": 4.4,
            "battery_temperature": 22,
        }
        return {
            "battery_states": [dict(battery), dict(battery, battery_soc=74.0)],
            "charge_plug_insert_state": 1,
            "charge_plug_input_voltage": 50.0,
            "charge_plug_input_current": 14.8,
            "emergency_stop_pedal_state": 0,
            "chassis_power_board_temperature": 47,
        }

    def get_chest_power_state(self):
        return {"fan_power_state": 1}

    def get_state(self, key):
        if key == "body_joint_states":
            return {
                "nums": len(WORLD.joints),
                "states": [{"name": n, "position": p, "velocity": 0.0, "effort": 0.0} for n, p in WORLD.joints.items()],
            }
        if key == "whole_body_status":
            return {"right_arm_error": 0, "left_arm_error": 0, "chassis_error": 0}
        raise KeyError(key)

    def get_end_state(self, key):
        joint = {"id": 1, "enable": True, "position": WORLD.gripper_position, "velocity": 0.0, "effort": WORLD.gripper_effort}
        side = {"controlled": True, "type": 1, "names": ["gripper"], "end_states": [joint]}
        return {"left_end_state": side, "right_end_state": side}

    def direct_move(self, key, action):
        WORLD.direct_moves.append((key, action))
        return 0


class Robot(RobotBody):
    """The current GDK's body interface: RobotBody and MotionControl merged, with new getters."""

    def get_joint_states(self):
        return RobotBody.get_state(self, "body_joint_states")

    def get_whole_body_status(self):
        return RobotBody.get_state(self, "whole_body_status")

    def get_end_state(self):
        return RobotBody.get_end_state(self, "end_state")

    def move_end_effector_joint(self, positions, velocities, group):
        # The omnipicker's joint range, as the real GDK enforces it.
        if len(positions) != len(velocities) or any(not -0.7854 <= p <= 0.0 for p in positions):
            raise RuntimeError("Failed to move end effector joint (servo)")
        WORLD.ee_moves.append((group, list(positions), list(velocities)))
        return 0

    def joint_control_request(self, req):
        return MotionControl.joint_control_request(self, req)

    def joint_servo_control(self, req, enable_low_latency=False):
        if not req.joint_names or len(req.joint_names) != len(req.joint_positions):
            raise RuntimeError("JointServoControlRequest failed")
        WORLD.servo_requests.append(req)
        for n, p in zip(req.joint_names, req.joint_positions):
            if n != WORLD.stuck_joint:
                WORLD.joints[n] = p
        return 0

    def clear_motion_control_error(self):
        return MotionControl.clear_motion_control_error(self)

    def clear_hal_error(self):
        return MotionControl.clear_hal_error(self)

    def set_control_mode(self, mode):
        WORLD.cleared.append(f"mode{mode}")
        WORLD.control_mode = mode
        return 0

    def get_joint_impedance(self):
        return [Impedance(kp=k, kv=20.0) for k in WORLD.kp]

    def set_joint_impedance(self, impedances, control_group):
        # The real GDK refuses joint impedance parameters outside joint impedance mode.
        if WORLD.control_mode != 3:
            raise RuntimeError("SetJointImpedance failed: not in joint impedance mode")
        start, count = {0: (0, 7), 1: (7, 7), 2: (0, 14)}[control_group]
        if len(impedances) != count:
            raise RuntimeError("SetJointImpedance failed: wrong length")
        WORLD.kp[start : start + count] = [float(i.kp) for i in impedances]
        return 0

    def get_motion_control_status(self):
        return MotionControl.get_motion_control_status(self)

    def __getattribute__(self, name):
        if name in ("get_state", "direct_move"):
            raise AttributeError(name)
        return object.__getattribute__(self, name)


class MotionControl:
    def joint_control_request(self, req):
        # The GDK plans from where the joints are, and refuses a plan of zero length.
        if all(abs(WORLD.joints[n] - p) < 1e-9 for n, p in zip(req.joint_names, req.joint_positions)):
            raise RuntimeError("JointControlRequest failed: filter positions size must be larger than 1")
        WORLD.joint_requests.append(req)
        for n, p in zip(req.joint_names, req.joint_positions):
            if n != WORLD.stuck_joint:
                WORLD.joints[n] = p
        return 0

    def clear_motion_control_error(self):
        WORLD.cleared.append("motion_control")
        raise RuntimeError("ClearMotionControlError failed")

    def clear_hal_error(self):
        WORLD.cleared.append("hal")
        return 0

    def get_motion_control_status(self):
        return SimpleNamespace(
            mode=1,
            control_mode=WORLD.control_mode,
            error_code=0,
            error_msg="",
            frame_names=["arm_l_end_link"],
            collision_pairs_1=[],
            collision_pairs_2=[],
        )


class Camera:
    def get_latest_image(self, camera_type, timeout):
        return WORLD.images.get(camera_type)

    def get_image_shape(self, camera_type):
        img = WORLD.images.get(camera_type)
        return (img.width, img.height) if img else (0, 0)

    def get_image_fps(self, camera_type):
        return 30.0

    def get_camera_intrinsic(self, camera_type):
        return SimpleNamespace(intrinsic=[100.0, 100.0, 1.0, 0.5], distortion=[0.0] * 8)


class Lidar:
    def get_latest_pointcloud(self, lidar_type, timeout):
        return WORLD.cloud


class UltrasonicRadar:
    def get_latest_ultrasonic_radar(self):
        # As G2-Genie reports it: id 5 has no echo (65535 mm).
        mm = [596, 588, 1824, 2194, 1664, 65535, 2013, 1801]
        datas = [{"id": i, "distance_mm": d, "fault_state": 0} for i, d in enumerate(mm)]
        datas[7]["fault_state"] = WORLD.uss_fault
        return {"timestamp_ns": 1797457995066797800, "ultrasonic_radar_datas": datas}


class Imu:
    def get_latest_imu(self, imu_type, timeout):
        # Level and turning counterclockwise at 1 rad/s, acceleration in g as on G2-Genie. Like
        # its chassis IMU, kImuChassis is mounted z-down (front-right-down); the others z-up.
        if imu_type == ImuType.kImuChassis:
            return SimpleNamespace(
                timestamp_ns=1,
                angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=-1.0),
                linear_acceleration=SimpleNamespace(x=0.0, y=0.0, z=-1.0),
            )
        return SimpleNamespace(
            timestamp_ns=1,
            angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=1.0),
            linear_acceleration=SimpleNamespace(x=0.0, y=0.0, z=1.0),
        )


class Slam:
    def get_odom_info(self):
        return WORLD.odom

    def get_slam_state(self):
        return SimpleNamespace(state=1, message="localized")


class Pnc:
    def get_task_state(self):
        t = WORLD.task
        if t["state"] == 2 and t["task_id"] != WORLD.control_task_id:
            WORLD.task_polls_until_done -= 1
            if WORLD.task_polls_until_done <= 0:
                t["state"] = 9
        return SimpleNamespace(**t)

    def _start(self, kind, req):
        WORLD.pnc_requests.append((kind, req))
        WORLD.task = {"task_id": WORLD.task["task_id"] + 1, "state": 2, "type": 1, "message": ""}
        return 0

    def relative_move(self, req):
        return self._start("relative", req)

    def normal_navi(self, req):
        return self._start("normal", req)

    def cancel_task(self, task_id):
        assert task_id == WORLD.task["task_id"]
        WORLD.task["state"] = 7
        return 0

    def request_chassis_control(self, control_mode):
        # Like the G2: control is a Pnc task (type 3 on the robot, though the GDK header says
        # 2), refused (only logged) unless the current task is idle, cancelled, failed or succeeded.
        WORLD.chassis_control.append(control_mode)
        if WORLD.task["state"] in (0, 7, 8, 9):
            WORLD.task = {"task_id": WORLD.task["task_id"] + 1, "state": 2, "type": 3, "message": ""}
            WORLD.control_task_id = WORLD.task["task_id"]

    def move_chassis(self, twist):
        # Twists only reach the chassis while the control task runs.
        t = WORLD.task
        held = t["task_id"] == WORLD.control_task_id and t["state"] == 2
        (WORLD.twists if held else WORLD.ignored_twists).append((twist.linear.x, twist.linear.y, twist.angular.z))


class TF:
    """The GDK's TF tree, with only AgiBot's odom frame."""

    def _at(self, target_frame, source_frame, time_ns):
        # Like G2-Genie: lookup_transform("odom", "base_link") gives odom's pose in base_link (the
        # stored base_link -> odom transform), the inverse of base_link's pose in odom.
        assert (target_frame, source_frame) == ("odom", "base_link")
        if WORLD.odom_path is None:
            raise RuntimeError("frame odom does not exist")
        x, y, yaw = WORLD.odom_path(time_ns / 1e9)
        c, s = math.cos(yaw), math.sin(yaw)
        ix, iy, iyaw = -(c * x + s * y), s * x - c * y, -yaw
        return SimpleNamespace(
            translation=SimpleNamespace(x=ix, y=iy, z=0.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(iyaw / 2), w=math.cos(iyaw / 2)),
        )

    def lookup_transform_latest(self, target_frame, source_frame, return_timestamp=False):
        stamp = time.time_ns() - int(WORLD.tf_lag_s * 1e9)
        return self._at(target_frame, source_frame, stamp), (stamp if return_timestamp else None)

    def lookup_transform(self, target_frame, source_frame, time_ns):
        return self._at(target_frame, source_frame, time_ns)


class Map:
    def get_all_map(self):
        return SimpleNamespace(maps=[SimpleNamespace(id=1, name="lab")], count=1)


def image(width, height, data, encoding="UNCOMPRESSED", color_format="RGB", bit_depth=8):
    return SimpleNamespace(
        timestamp_ns=1_700_000_000_000_000_000,
        width=width,
        height=height,
        encoding=encoding,
        color_format=color_format,
        bit_depth=bit_depth,
        data=data,
    )


def cloud(points, pad=4):
    """A PointCloud2-style cloud of float32 x, y, z, intensity with ``pad`` bytes of padding per point."""
    step = 16 + pad
    data = b"".join(struct.pack("<ffff", *p) + b"\0" * pad for p in points)
    fields = [SimpleNamespace(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(["x", "y", "z", "intensity"])]
    return SimpleNamespace(
        timestamp_ns=1,
        width=len(points),
        height=1,
        point_step=step,
        row_step=step * len(points),
        is_bigendian=False,
        is_dense=False,
        fields=fields,
        data=data,
    )


def livox_cloud(points):
    """A cloud laid out as G2-Genie's Livox Mid-360s send it: float32 x, y, z, uint8 reflectivity and tag,
    float64 timestamp (22 bytes a point). ``points`` are (x, y, z, reflectivity, tag, timestamp)."""
    step = 22
    data = b"".join(struct.pack("<fffBBd", *p) for p in points)
    layout = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("reflectivity", 12, 2), ("tag", 13, 2), ("timestamp", 14, 8)]
    return SimpleNamespace(
        timestamp_ns=1,
        width=len(points),
        height=1,
        point_step=step,
        row_step=step * len(points),
        is_bigendian=False,
        is_dense=False,
        fields=[SimpleNamespace(name=n, offset=o, datatype=t, count=1) for n, o, t in layout],
        data=data,
    )
