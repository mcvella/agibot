import asyncio
import enum
import io
import itertools
import json
import math
import os
import random
import struct
import time
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import fake_gdk
import numpy as np
import pytest
from PIL import Image
from viam.components.arm import JointPositions
from viam.errors import NotSupportedError
from viam.media.video import CameraMimeType, ViamImage
from viam.proto.app.robot import ComponentConfig
from viam.resource.registry import Registry
from viam.utils import dict_to_struct

from agibot_d2 import base as d2_base
from agibot_d2 import camera as d2_camera
from agibot_d2 import d2
from agibot_d2 import leg as d2_leg
from agibot_d2 import lidar as d2_lidar
from agibot_d2 import movement_sensor as d2_movement_sensor
from agibot_d2 import odometry as d2_odometry
from agibot_d2 import power_sensor as d2_power_sensor
from agibot_g2 import arm, base, camera, face, g2, gripper, kinematics, lidar, movement_sensor, power_sensor, servo, ultrasonic
from agibot_g2 import gdk as gdk_mod
from agibot_g2.kinematics import Chain, matrix_to_quat, quat_to_ov
from agibot_x2 import arm as x2_arm
from agibot_x2 import base as x2_base
from agibot_x2 import camera as x2_camera
from agibot_x2 import gripper as x2_gripper
from agibot_x2 import lidar as x2_lidar
from agibot_x2 import movement_sensor as x2_movement_sensor
from agibot_x2 import odometry as x2_odometry
from agibot_x2 import power_sensor as x2_power_sensor
from agibot_x2 import voice as x2_voice
from agibot_x2 import x2

ROOT = os.path.join(os.path.dirname(__file__), "..")
ALL = [
    arm.G2LeftArm,
    arm.G2RightArm,
    arm.G2Head,
    arm.G2Body,
    gripper.G2LeftGripper,
    gripper.G2RightGripper,
    camera.G2Camera,
    lidar.G2Lidar,
    movement_sensor.G2MovementSensor,
    power_sensor.G2PowerSensor,
    ultrasonic.G2Ultrasonic,
    ultrasonic.G2UltrasonicCamera,
    base.G2Base,
    face.G2Face,
    g2.G2,
    x2_arm.X2LeftArm,
    x2_arm.X2RightArm,
    x2_arm.X2Head,
    x2_arm.X2Waist,
    x2_arm.X2LeftLeg,
    x2_arm.X2RightLeg,
    x2_gripper.X2LeftGripper,
    x2_gripper.X2RightGripper,
    x2_camera.X2Camera,
    x2_lidar.X2Lidar,
    x2_movement_sensor.X2MovementSensor,
    x2_odometry.X2LegOdometry,
    x2_power_sensor.X2PowerSensor,
    x2_base.X2Base,
    x2_voice.X2VoiceAssistant,
    x2.X2,
    d2.D2,
    d2_base.D2Base,
    d2_camera.D2Camera,
    d2_leg.D2Leg,
    d2_lidar.D2Lidar,
    d2_movement_sensor.D2MovementSensor,
    d2_odometry.D2Odometry,
    d2_power_sensor.D2PowerSensor,
]


def cfg(name="x", **attrs):
    return ComponentConfig(name=name, attributes=dict_to_struct(attrs))


def make(cls, **attrs):
    c = cfg(**attrs)
    cls.validate_config(c)
    return cls.new(c, {})


def test_meta_lists_every_registered_model():
    with open(os.path.join(ROOT, "meta.json")) as f:
        meta = json.load(f)
    in_meta = {m["model"] for m in meta["models"]}
    registered = {str(c.MODEL) for c in ALL}
    assert in_meta == registered
    for m in meta["models"]:
        assert os.path.exists(os.path.join(ROOT, m["markdown_link"])), m["markdown_link"]
    for c in ALL:
        assert not c.__abstractmethods__, (c, c.__abstractmethods__)
        Registry.lookup_resource_creator(c.API, c.MODEL)


# --- kinematics ---


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def _rz(a):
    return (math.cos(a / 2), 0.0, 0.0, math.sin(a / 2))


def _ry(a):
    return (math.cos(a / 2), 0.0, math.sin(a / 2), 0.0)


def test_quat_to_ov_known_values():
    assert quat_to_ov((1, 0, 0, 0)) == pytest.approx((0, 0, 1, 0), abs=1e-9)
    assert quat_to_ov(_rz(math.radians(90))) == pytest.approx((0, 0, 1, 90), abs=1e-9)
    # Pitched 90 degrees about y: z points along +x.
    assert quat_to_ov(_ry(math.radians(90))) == pytest.approx((1, 0, 0, 0), abs=1e-9)
    # Pointing straight down keeps the roll angle.
    q = _quat_mul(_ry(math.pi), _rz(math.radians(30)))
    assert quat_to_ov(q) == pytest.approx((0, 0, -1, 30), abs=1e-6)


def test_quat_to_ov_round_trip():
    rng = random.Random(1)
    for _ in range(200):
        lat, lon, theta = rng.uniform(0.05, math.pi - 0.05), rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
        q = _quat_mul(_quat_mul(_rz(lon), _ry(lat)), _rz(theta))
        ox, oy, oz, th = quat_to_ov(q)
        assert (ox, oy, oz) == pytest.approx((math.sin(lat) * math.cos(lon), math.sin(lat) * math.sin(lon), math.cos(lat)), abs=1e-9)
        assert th == pytest.approx(math.degrees(theta), abs=1e-6)


# Quaternions and the orientation vector the RDK's spatialmath.QuatToOVD returns for each
# (rdk 24675091d). The first rows are within the pole radius, where theta is the heading.
_RDK_QUAT_TO_OV = [
    (
        (0.34201962239933315, -0.0008726641829491543, 0.0015114987028135175, 0.93969118955256392),
        (-0.000606145257124, 0.00343762057678, 0.999993907658, 140),
    ),
    (
        (0.93968367558942723, 0.0021816546423732855, -0.0037787366851590393, 0.34201688754040993),
        (-0.00560930889384, -0.00668491402621, 0.999961923064, 40),
    ),
    (
        (0.99142070056189868, -0.0064498435004203261, 0.0026716126530580567, -0.13052301138881972),
        (0.00698109016957, 0.0120916028659, 0.999902524009, -15),
    ),
    (
        (0.81915204428867994, -7.1484501236417518e-07, 5.0053986630900884e-07, 0.57357643635082767),
        (0.0, 1.74532925199e-06, 0.999999999998, 70),
    ),
    (
        (0.38268343236508984, 0, 0, 0.92387953251128674),
        (0, 0, 1, 135),
    ),
    (
        (0.0020769918153851754, -0.13052574491409838, 0.99144146374777631, 0.0015937318737564597),
        (0.00370238553124, 0.00370238553124, -0.999986292247, -15),
    ),
    (
        (0.99141947742601522, -0.006611086869220714, 0.0027384018432579042, -0.13052285035992578),
        (0.00715560565315, 0.0123938725502, 0.999897589372, -75),
    ),
    (
        (0.96584307308020068, -0.0011408334242869816, 0.013039785708338523, 0.25879687144703356),
        (0.0245982851596, 0.00895304361209, 0.999657324976, 10),
    ),
    (
        (0.70656162748431361, 0.027760881951371896, 0.027760881951371899, 0.7065616274843135),
        (0.0784590957278, 0.0, 0.996917333733, 90),
    ),
    (
        (0.0082002610128482298, 0.98477025455059297, -0.17364156567641231, 0.0029846509218903767),
        (0.00303057857374, -0.0171872651682, -0.999847695156, 120),
    ),
]


@pytest.mark.parametrize("q,want", _RDK_QUAT_TO_OV)
def test_quat_to_ov_matches_rdk(q, want):
    got = quat_to_ov(q)
    assert got[:3] == pytest.approx(want[:3], abs=1e-6)
    # quat_to_ov is the SDK's spatialmath (Rust); near the poles its theta and the RDK's (Go) differ by ~0.001 degrees.
    assert got[3] == pytest.approx(want[3], abs=0.01)


def test_quat_to_ov_heading_steady_while_nearly_upright():
    # a robot standing nearly upright sways through every tilt direction. the heading we
    # report must not follow the sway, which is what scrambled the X2's IMU heading.
    heading = math.radians(25)
    for tilt_deg in (0.0, 0.01, 0.3, 0.8):
        for lon_deg in range(-180, 180, 30):
            lon = math.radians(lon_deg)
            q = _quat_mul(_quat_mul(_rz(lon), _ry(math.radians(tilt_deg))), _rz(heading - lon))
            assert quat_to_ov(q)[3] == pytest.approx(25, abs=0.01)  # the scrambled heading was off by tens of degrees


def test_matrix_to_quat_matches_axis_angle():
    for angle in (0.3, 2.0, 3.0, -2.5):
        for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
            q = matrix_to_quat(kinematics._axis_angle(axis, angle))
            expected = (math.cos(angle / 2), *(a * math.sin(angle / 2) for a in axis))
            sign = 1 if q[0] * expected[0] + sum(a * b for a, b in zip(q[1:], expected[1:])) > 0 else -1
            assert tuple(sign * v for v in q) == pytest.approx(expected, abs=1e-9)


def test_chains():
    left = Chain.load("g2_left_arm.urdf")
    assert left.joint_names == fake_gdk.ARM_L
    assert Chain.load("g2_right_arm.urdf").joint_names == fake_gdk.ARM_R
    assert Chain.load("g2_head.urdf").joint_names == fake_gdk.HEAD
    assert Chain.load("g2_body.urdf").joint_names == fake_gdk.BODY
    # Straight arm: shoulder 0.069 + 0.1745, upper arm 0.332, forearm 0.278, flange 0.09 along the base z.
    m = left.forward([0.0] * 7)
    assert math.dist([m[0][3], m[1][3], m[2][3]], [0, 0, 0]) == pytest.approx(0.069 + 0.1745 + 0.332 + 0.278 + 0.09, abs=0.03)


def test_chains_match_robot():
    """Body + arm forward kinematics against the flange poses a G2 reported with these joint positions."""
    body = Chain.load("g2_body.urdf")
    q_body = [-0.10055571153904842, 0.17379171117282635, -0.06499215674306467, 0.0, 0.0]
    cases = {
        "g2_left_arm.urdf": (
            [
                1.526182253265562,
                -1.6113279741102213,
                1.3236964696853268,
                1.0092217795268383,
                0.2269450273482393,
                0.6439080898438426,
                0.13606289746296585,
            ],
            (0.42757806920940616, 0.27885958274906714, 0.8812227716124031),
            (0.7330357951816466, 0.061115566469696, 0.675511899001135, 0.051059620301957404),
        ),
        "g2_right_arm.urdf": (
            [
                -1.7834226421736321,
                -1.5547292762013667,
                -1.4770753737140423,
                0.9973077821794273,
                0.06157063324275614,
                1.0123120317609338,
                0.06043860335819616,
            ],
            (0.302022866432092, -0.28956419373451786, 0.8463032247168771),
            (0.7775131289561774, 0.06745281485055588, 0.6215309530144895, -0.06799063549057076),
        ),
    }
    for urdf, (q_arm, pos, quat) in cases.items():
        m = kinematics._mul(body.forward(q_body), Chain.load(urdf).forward(q_arm))
        assert [m[0][3], m[1][3], m[2][3]] == pytest.approx(pos, abs=1e-4)
        assert abs(sum(a * b for a, b in zip(matrix_to_quat(m), quat))) == pytest.approx(1.0, abs=1e-6)


def test_chains_have_one_collision_per_link():
    import xml.etree.ElementTree as ET

    for urdf in ("g2_left_arm.urdf", "g2_right_arm.urdf", "g2_body.urdf", "g2_head.urdf"):
        links = ET.fromstring(Chain.load(urdf).urdf).findall("link")
        assert all(len(link.findall("collision")) <= 1 for link in links), urdf
        assert sum(len(link.findall("collision")) for link in links) >= 2, urdf


# --- arms ---


async def test_arm_moves_and_reads(fake):
    a = make(arm.G2LeftArm, speed_degs_per_sec=30)
    await a.move_to_joint_positions(JointPositions(values=[10, 20, 0, -30, 0, 0, 0]))
    got = (await a.get_joint_positions()).values
    assert got == pytest.approx([10, 20, 0, -30, 0, 0, 0])
    req = fake.joint_requests[-1]
    assert req.joint_names == fake_gdk.ARM_L
    assert req.joint_velocities == pytest.approx([math.radians(30)] * 7)
    pose = await a.get_end_position()
    assert pose.o_x**2 + pose.o_y**2 + pose.o_z**2 == pytest.approx(1.0)
    fmt, data = await a.get_kinematics()
    assert b"idx21_arm_l_joint1" in data
    assert not await a.is_moving()


@pytest.mark.parametrize("cls", [arm.G2LeftArm, arm.G2RightArm, arm.G2Head, arm.G2Body])
async def test_kinematic_model_matches_urdf_and_has_speed_limits(fake, cls):
    a = make(cls, speed_degs_per_sec=25)
    model = await a.get_kinematic_model()
    joints = {j.id: j for j in model.joints}
    for joint in a.chain.movable:
        got = joints[joint.name]
        assert got.limits.min == pytest.approx(math.degrees(joint.lower))
        assert got.limits.max == pytest.approx(math.degrees(joint.upper))
        assert got.limits.max_velocity == 25
        assert got.limits.max_acceleration == arm.MAX_ACCEL_DEGS_PER_SEC2
    boxed = {link.id for link in model.links if link.collision}
    root = ET.fromstring(a.chain.urdf)
    assert boxed == {link.get("name") for link in root.findall("link") if link.find("collision") is not None}


async def test_kinematic_model_not_served_for_custom_urdf(fake):
    from viam.errors import NotSupportedError

    a = make(arm.G2Head, model_path=os.path.join(kinematics.KINEMATICS_DIR, "g2_head.urdf"))
    with pytest.raises(NotSupportedError):
        await a.get_kinematic_model()


def _points(*pts):
    from datetime import timedelta

    from viam.components.arm import Arm

    return [Arm.TrajectoryPoint(time=timedelta(seconds=t), positions=list(p)) for t, p in pts]


async def _batches(*batches, gap=0.0):
    for b in batches:
        yield b
        await asyncio.sleep(gap)


async def test_arm_streamed_follows_timed_points(fake):
    a = make(arm.G2Head)
    stream = _batches(
        _points((0, [0, 0, 0]), (0.2, [10, 0, 5])),
        _points((0.4, [20, 0, 10])),
        gap=0.05,
    )
    updates = [u async for u in a.move_through_joint_positions_streamed(stream)]
    assert len(updates) == 2
    assert (await a.get_joint_positions()).values == pytest.approx([20, 0, 10], abs=1e-6)
    # Streaming servos the joints; joint_control_request plans and blocks per target, which stutters.
    assert fake.joint_requests == []
    assert all(list(r.joint_names) == fake_gdk.HEAD for r in fake.servo_requests)
    assert all(r.control_period == servo.CONTROL_PERIOD_S for r in fake.servo_requests)
    sent = [math.degrees(r.joint_positions[0]) for r in fake.servo_requests]
    # About one request per servo period, never going backwards.
    assert len(sent) >= 0.4 / servo.PERIOD_S / 2
    assert all(b >= a - 1e-9 for a, b in zip(sent, sent[1:]))
    assert any(0 < v < 20 for v in sent)
    # The joints are timed together: joint 2 is at half of joint 0 all along.
    for r in fake.servo_requests:
        assert r.joint_positions[2] == pytest.approx(r.joint_positions[0] / 2, abs=1e-9)
    assert not await a.is_moving()


async def test_arms_streaming_together_share_servo_requests(fake):
    # The arms share one GDK object, so their joints go out in one servo request per period.
    body, right = make(arm.G2Body), make(arm.G2RightArm)

    async def stream(group, end):
        async for _ in group.move_through_joint_positions_streamed(_batches(_points((0, [0] * len(end)), (0.4, end)))):
            pass

    await asyncio.gather(stream(body, [-5, 5, 0, 0, 0]), stream(right, [5, 0, 0, -5, 0, 0, 0]))
    both = [r for r in fake.servo_requests if set(r.joint_names) == set(fake_gdk.BODY) | set(fake_gdk.ARM_R)]
    assert len(both) >= 0.4 / servo.PERIOD_S / 2
    assert fake.joint_requests == []


async def test_arm_streamed_needs_servo_control(fake, monkeypatch):
    from viam.errors import NotSupportedError

    monkeypatch.delattr(fake_gdk, "JointServoControlReq")
    a = make(arm.G2Head)
    with pytest.raises(NotSupportedError):
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [0, 0, 0]), (1, [10, 0, 0])))):
            pass


async def test_arm_streamed_fails_when_servo_fails(fake, monkeypatch):
    def refuse(self, req, enable_low_latency=False):
        raise RuntimeError("JointServoControlRequest failed")

    monkeypatch.setattr(fake_gdk.Robot, "joint_servo_control", refuse)
    a = make(arm.G2Head)
    with pytest.raises(RuntimeError, match="joint servo control failed"):
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [0, 0, 0]), (1, [10, 0, 0])))):
            pass
    assert not await a.is_moving()


async def test_arm_streamed_refuses_far_start_and_bad_points(fake):
    a = make(arm.G2Head)
    with pytest.raises(ValueError, match="first point"):
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [10, 0, 0]), (1, [20, 0, 0])))):
            pass
    with pytest.raises(ValueError, match="strictly increase"):
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [0, 0, 0]), (0, [1, 0, 0])))):
            pass
    with pytest.raises(ValueError, match="outside"):
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [0, 0, 0]), (1, [0, 0, 80])))):
            pass
    assert not await a.is_moving()


async def test_arm_streamed_stops(fake):
    a = make(arm.G2Head)

    async def run():
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [0, 0, 0]), (5, [40, 0, 0])))):
            pass

    task = asyncio.create_task(run())
    await asyncio.sleep(0.3)
    assert await a.is_moving()
    await a.stop()
    stopped = len(fake.servo_requests)
    with pytest.raises(RuntimeError, match="interrupted"):
        await task
    assert 0 < (await a.get_joint_positions()).values[0] < 10
    # Ending the servo stream is the stop: no planned hold, which the GDK refuses at rest.
    assert fake.joint_requests == []
    await asyncio.sleep(5 * servo.PERIOD_S)
    assert len(fake.servo_requests) <= stopped + 1


async def test_arm_streamed_fails_when_joint_lags(fake):
    fake.stuck_joint = fake_gdk.HEAD[0]
    a = make(arm.G2Head)
    with pytest.raises(RuntimeError, match="behind"):
        async for _ in a.move_through_joint_positions_streamed(_batches(_points((0, [0, 0, 0]), (0.5, [30, 0, 0])))):
            pass


@pytest.mark.parametrize("cls", [arm.G2LeftArm, arm.G2RightArm, arm.G2Head, arm.G2Body])
async def test_3d_models_match_colliders(fake, cls):
    # Viam's viewer draws a link's model at its collider, so every model needs a box and every box a model.
    a = make(cls)
    models = await a.get_3d_models()
    root = ET.fromstring(a.chain.urdf)
    boxed = {link.get("name") for link in root.findall("link") if link.find("collision") is not None}
    assert set(models) == boxed
    for mesh in models.values():
        assert mesh.content_type == "model/gltf-binary"
        assert mesh.mesh[:4] == b"glTF"


async def test_arm_rejects_out_of_limits(fake):
    a = make(arm.G2RightArm)
    with pytest.raises(ValueError, match="outside"):
        await a.move_to_joint_positions(JointPositions(values=[0, 0, 0, 90, 0, 0, 0]))
    assert fake.joint_requests == []


async def test_arm_clamps_targets_just_past_a_limit(fake):
    # The robot rests at joint 6 = 1.012312 rad against a 1.0123 limit; moving to where it is must work.
    a = make(arm.G2RightArm)
    await a.move_to_joint_positions(JointPositions(values=[0, 0, 0, 0, 0, math.degrees(1.0123120317609338), 0]))
    assert fake.joint_requests[-1].joint_positions[5] == pytest.approx(1.0123)


async def test_arm_stop_at_rest_sends_nothing(fake):
    # viam-server stops every arm at shutdown; a hold at rest is a command the GDK rejects.
    b = make(arm.G2Body)
    await b.stop()
    assert fake.joint_requests == []


async def test_arms_moving_together_send_joint_requests_one_at_a_time(fake, monkeypatch):
    # The arms share one GDK object; two joint_control_requests at once fail there with "Broken promise".
    real = fake_gdk.Robot.joint_control_request
    in_flight = 0

    def request(self, req):
        nonlocal in_flight
        in_flight += 1
        try:
            if in_flight > 1:
                raise RuntimeError("std::future_error: Broken promise")
            time.sleep(0.05)
            return real(self, req)
        finally:
            in_flight -= 1

    monkeypatch.setattr(fake_gdk.Robot, "joint_control_request", request)
    arms = [make(arm.G2LeftArm), make(arm.G2RightArm), make(arm.G2Head)]
    targets = [[5, 0, 0, -5, 0, 0, 0], [5, 0, 0, -5, 0, 0, 0], [0, 0, 5]]
    await asyncio.gather(*(m.move_to_joint_positions(JointPositions(values=t)) for m, t in zip(arms, targets)))
    assert len(fake.joint_requests) >= 3


async def test_arm_reports_stall(fake, monkeypatch):
    monkeypatch.setattr(arm, "STALL_TIMEOUT_S", 0.5)
    fake.stuck_joint = fake_gdk.HEAD[0]
    h = make(arm.G2Head)
    with pytest.raises(RuntimeError, match="stopped"):
        await h.move_to_joint_positions(JointPositions(values=[20, 0, 0]))


async def test_read_only_body(fake):
    b = make(arm.G2Body, read_only=True)
    with pytest.raises(PermissionError):
        await b.move_to_joint_positions(JointPositions(values=[0] * 5))
    assert len((await b.get_joint_positions()).values) == 5


# --- manual mode ---

LOW_KP = [50.0, 50.0, 50.0, 60.0, 30.0, 30.0, 30.0]
ROBOT_KP = [400.0, 400.0, 400.0, 500.0, 200.0, 200.0, 200.0]


def left_targets(fake):
    """Left arm targets the servo stream has sent, oldest first."""
    return [list(r.joint_positions) for r in fake.servo_requests if list(r.joint_names) == fake_gdk.ARM_L]


async def test_arm_manual_mode_follows_and_restores(fake, monkeypatch):
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    a = make(arm.G2LeftArm)
    assert (await a.get_properties()).support_manual_mode
    assert not await a.get_manual_mode()
    await a.set_manual_mode(True)
    assert await a.get_manual_mode()
    assert fake.control_mode == 3
    assert fake.kp == LOW_KP + ROBOT_KP
    # The arm's own position streams as its target. A sag under gravity smaller than the deadband
    # doesn't move it: following the sag would let the arm creep down.
    fake.joints[fake_gdk.ARM_L[1]] = math.radians(1)
    await asyncio.sleep(0.05)
    assert left_targets(fake)
    assert all(t == [0.0] * 7 for t in left_targets(fake))
    # Someone pushes joint 1 and holds it there (a stuck joint ignores commands, like a hand would):
    # the target follows to the pushed pose.
    fake.stuck_joint = fake_gdk.ARM_L[0]
    fake.joints[fake_gdk.ARM_L[0]] = 0.3
    await asyncio.sleep(0.05)
    assert left_targets(fake)[-1][0] == pytest.approx(0.3)
    with pytest.raises(RuntimeError, match="manual mode"):
        await a.move_to_joint_positions(JointPositions(values=[0] * 7))
    await a.stop()  # stop is not a way out of manual mode
    assert await a.get_manual_mode()
    fake.stuck_joint = None
    await a.set_manual_mode(False)
    assert not await a.get_manual_mode()
    assert fake.joint_requests == []  # planned moves refuse a target the arm is at
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    sent = len(fake.servo_requests)
    await asyncio.sleep(0.05)
    assert len(fake.servo_requests) == sent  # the stream has ended
    assert left_targets(fake)[-1][0] == pytest.approx(0.3)  # the last target is the pushed pose


async def test_manual_mode_follows_small_moves_until_the_arm_settles(fake, monkeypatch):
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    monkeypatch.setattr(arm, "MANUAL_SETTLE_S", 0.05)
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    fake.stuck_joint = fake_gdk.ARM_L[0]
    fake.joints[fake_gdk.ARM_L[0]] = 0.3  # past the deadband: following starts
    await asyncio.sleep(0.03)
    fake.joints[fake_gdk.ARM_L[0]] = 0.31  # a small move while following is followed too
    await asyncio.sleep(0.03)
    assert left_targets(fake)[-1][0] == pytest.approx(0.31)
    await asyncio.sleep(0.15)  # still for longer than MANUAL_SETTLE_S: back to the deadband
    fake.joints[fake_gdk.ARM_L[0]] = 0.32
    await asyncio.sleep(0.05)
    assert left_targets(fake)[-1][0] == pytest.approx(0.31)
    fake.stuck_joint = None
    await a.set_manual_mode(False)


async def test_manual_mode_clamps_targets_to_joint_limits(fake, monkeypatch):
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    a = make(arm.G2LeftArm)
    upper = a.chain.movable[5].upper
    await a.set_manual_mode(True)
    # Joint 6 pushed against its end stop reads past its limit; the GDK refuses that as a target.
    fake.stuck_joint = fake_gdk.ARM_L[5]
    fake.joints[fake_gdk.ARM_L[5]] = upper + 0.01
    await asyncio.sleep(0.05)
    assert left_targets(fake)[-1][5] == pytest.approx(upper)
    assert await a.get_manual_mode()
    fake.stuck_joint = None
    await a.set_manual_mode(False)


async def test_manual_mode_needs_servo_control(fake, monkeypatch):
    monkeypatch.setattr(servo, "supported", lambda: False)
    a = make(arm.G2LeftArm)
    assert not (await a.get_properties()).support_manual_mode
    with pytest.raises(NotSupportedError):
        await a.set_manual_mode(True)
    assert fake.control_mode == 1


async def test_manual_mode_enable_failure_returns_to_position_mode(fake, monkeypatch):
    def refuse(self, impedances, control_group):
        raise RuntimeError("SetJointImpedance failed")

    monkeypatch.setattr(fake_gdk.Robot, "set_joint_impedance", refuse)
    a = make(arm.G2LeftArm)
    with pytest.raises(RuntimeError, match="SetJointImpedance"):
        await a.set_manual_mode(True)
    assert fake.control_mode == 1
    assert not await a.get_manual_mode()


async def test_manual_mode_ends_when_controller_leaves_impedance(fake):
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    fake.control_mode = 1  # e.g. collision detection tripped it back to position control
    assert not await a.get_manual_mode()
    assert a._manual_task is None
    assert fake.cleared == ["mode3"]  # the controller chose the mode; we don't switch it again
    await a.move_to_joint_positions(JointPositions(values=[0.1] + [0] * 6))  # moves work again


async def test_close_leaves_manual_mode(fake):
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    await a.close()
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    await a.close()  # idempotent


async def test_manual_mode_reenable_after_cancelled_leave_restarts_follow(fake, monkeypatch):
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    original = fake_gdk.Robot.set_joint_impedance

    def slow(self, impedances, control_group):
        time.sleep(0.2)
        return original(self, impedances, control_group)

    monkeypatch.setattr(fake_gdk.Robot, "set_joint_impedance", slow)
    task = asyncio.create_task(a.set_manual_mode(False))
    await asyncio.sleep(0.05)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    monkeypatch.undo()
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    await a.set_manual_mode(True)
    assert a._manual_task is not None
    fake.stuck_joint = fake_gdk.ARM_L[0]
    fake.joints[fake_gdk.ARM_L[0]] = 0.3
    await asyncio.sleep(0.05)
    assert fake.servo_requests[-1].joint_positions[0] == pytest.approx(0.3)
    fake.stuck_joint = None
    await a.set_manual_mode(False)
    await asyncio.sleep(0.25)  # the cancelled slow call's worker thread finishes inside the test


async def test_manual_mode_restores_robot_stiffness_after_controller_left(fake):
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    fake.control_mode = 1
    assert not await a.get_manual_mode()
    assert fake.kp[:7] == LOW_KP  # the restore was refused outside mode 3
    await a.set_manual_mode(True)
    await a.set_manual_mode(False)
    assert fake.kp == ROBOT_KP * 2
    assert fake.control_mode == 1


async def test_manual_mode_overlapping_enable_and_disable_leave_no_follow_task(fake, monkeypatch):
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    a = make(arm.G2LeftArm)
    await asyncio.gather(a.set_manual_mode(True), a.set_manual_mode(False))
    await asyncio.sleep(0.05)
    if await a.get_manual_mode():
        await a.set_manual_mode(False)
    sent = len(fake.servo_requests)
    fake.joints[fake_gdk.ARM_L[0]] += 0.3
    await asyncio.sleep(0.05)
    assert len(fake.servo_requests) == sent


async def test_manual_mode_cancelled_enable_restores_robot(fake, monkeypatch):
    original = fake_gdk.Robot.set_joint_impedance

    def slow(self, impedances, control_group):
        result = original(self, impedances, control_group)
        time.sleep(0.2)
        return result

    monkeypatch.setattr(fake_gdk.Robot, "set_joint_impedance", slow)
    a = make(arm.G2LeftArm)
    task = asyncio.create_task(a.set_manual_mode(True))
    await asyncio.sleep(0.05)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    assert not await a.get_manual_mode()


async def test_arm_manual_mode_kp_setting(fake):
    a = make(arm.G2RightArm, manual_mode_kp=[100] * 7)
    await a.set_manual_mode(True)
    assert fake.kp == ROBOT_KP + [100.0] * 7
    await a.set_manual_mode(False)
    for bad in ([100] * 6, [100] * 6 + [0], "soft"):
        with pytest.raises(ValueError, match="manual_mode_kp"):
            arm.G2RightArm.validate_config(cfg(manual_mode_kp=bad))


@pytest.mark.parametrize("cls", [arm.G2Head, arm.G2Body])
async def test_head_and_body_have_no_manual_mode(fake, cls):
    m = make(cls)
    assert not (await m.get_properties()).support_manual_mode
    with pytest.raises(NotSupportedError):
        await m.set_manual_mode(True)
    await m.set_manual_mode(False)  # nothing to leave
    assert not await m.get_manual_mode()
    assert fake.cleared == []


async def test_read_only_arm_has_no_manual_mode(fake):
    a = make(arm.G2LeftArm, read_only=True)
    assert not (await a.get_properties()).support_manual_mode
    with pytest.raises(PermissionError):
        await a.set_manual_mode(True)


async def test_position_mode_returns_after_last_arm_leaves_manual(fake):
    left, right = make(arm.G2LeftArm), make(arm.G2RightArm)
    await left.set_manual_mode(True)
    await left.set_manual_mode(True)  # already on: nothing more happens
    await right.set_manual_mode(True)
    assert fake.kp == LOW_KP * 2
    await left.set_manual_mode(False)
    assert fake.control_mode == 3
    assert fake.kp == ROBOT_KP + LOW_KP
    await right.set_manual_mode(False)
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    assert fake.cleared == ["mode3", "mode1"]


# --- grippers ---


async def test_gripper_sides(fake):
    left = make(gripper.G2LeftGripper, settle_sec=0.3)
    right = make(gripper.G2RightGripper, settle_sec=0.3)
    await left.open()
    assert fake.ee_moves[-1] == ("left_tool", [gripper.OMNIPICKER_OPEN_RAD], [0.2])
    fake.gripper_effort = 20.0
    assert await right.grab() is True
    assert fake.ee_moves[-1] == ("right_tool", [gripper.OMNIPICKER_CLOSED_RAD], [0.2])
    await left.do_command({"command": "set_position", "position": 0.5})
    assert fake.ee_moves[-1][1] == [gripper.OMNIPICKER_OPEN_RAD / 2]
    # Closing all the way on nothing pushes hard too, but is not holding anything.
    fake.gripper_position = 0.0
    assert await right.grab() is False
    assert fake.direct_moves == []


async def test_gripper_percent_open(fake):
    g = make(gripper.G2RightGripper, settle_sec=0.3)
    await g.set_percent_open(1.0)
    assert fake.ee_moves[-1][1] == [gripper.OMNIPICKER_OPEN_RAD]
    await g.set_percent_open(0.0)
    assert fake.ee_moves[-1][1] == [gripper.OMNIPICKER_CLOSED_RAD]
    await g.set_percent_open(0.25)
    assert fake.ee_moves[-1][1] == [pytest.approx(gripper.OMNIPICKER_OPEN_RAD * 0.25)]
    fake.gripper_position = gripper.OMNIPICKER_OPEN_RAD * 0.25
    assert await g.get_percent_open() == pytest.approx(0.25)
    assert (await g.get_properties()).percent_open_supported


async def test_gripper_percent_open_mapping(fake):
    g = make(gripper.G2RightGripper, settle_sec=0.3, open_position=0.2, closed_position=0.8)
    for p, position in ((0.0, 0.8), (0.5, 0.5), (1.0, 0.2)):
        await g.set_percent_open(p)
        assert fake.ee_moves[-1][1] == [pytest.approx(gripper.omnipicker_joint(position))]
        assert not await g.is_moving()
    sent = len(fake.ee_moves)
    for bad in (-0.1, 1.5, float("nan")):
        with pytest.raises(ValueError):
            await g.set_percent_open(bad)
    assert len(fake.ee_moves) == sent
    fake.gripper_position = gripper.omnipicker_joint(0.5)
    assert await g.get_percent_open() == pytest.approx(0.5)
    fake.gripper_position = gripper.OMNIPICKER_OPEN_RAD  # past open_position
    assert await g.get_percent_open() == 1.0
    fake.gripper_position = gripper.OMNIPICKER_CLOSED_RAD  # past closed_position
    assert await g.get_percent_open() == 0.0


async def test_gripper_new_target_replaces_move(fake, monkeypatch):
    g = make(gripper.G2RightGripper, settle_sec=10)
    ticks = itertools.count()

    async def joints():  # the position never stops changing, so only a newer move or stop ends one
        return [{"position": next(ticks) * 0.01}]

    monkeypatch.setattr(g, "_joints", joints)
    first = asyncio.create_task(g.set_percent_open(1.0))
    await asyncio.sleep(0.1)
    assert await g.is_moving()
    second = asyncio.create_task(g.set_percent_open(0.0))
    assert await asyncio.wait_for(first, 1.0) is None
    await asyncio.sleep(0.1)  # the second target goes out once the first move lets go
    assert await g.is_moving() and not second.done()
    assert fake.ee_moves[-1][1] == [gripper.OMNIPICKER_CLOSED_RAD]
    await g.stop()
    await asyncio.wait_for(second, 1.0)
    assert not await g.is_moving()
    assert fake.ee_moves[-1][1] == [gripper.OMNIPICKER_CLOSED_RAD]


async def test_gripper_hands_move_one_at_a_time(fake, monkeypatch):
    # The real controller drops an end-effector command that arrives while the other hand is still moving.
    moving_until = {}
    send = fake_gdk.Robot.move_end_effector_joint

    def move(robot, positions, velocities, group):
        if any(time.monotonic() < t for g, t in moving_until.items() if g != group):
            return 0
        moving_until[group] = time.monotonic() + 0.2
        return send(robot, positions, velocities, group)

    monkeypatch.setattr(fake_gdk.Robot, "move_end_effector_joint", move)
    left, right = make(gripper.G2LeftGripper, settle_sec=0.3), make(gripper.G2RightGripper, settle_sec=0.3)
    await asyncio.gather(left.grab(), right.grab())
    assert sorted(g for g, _, _ in fake.ee_moves) == ["left_tool", "right_tool"]


async def test_gripper_failed_command_raises(fake, monkeypatch):
    monkeypatch.setattr(fake_gdk.Robot, "move_end_effector_joint", lambda *args: False)
    with pytest.raises(RuntimeError):
        await make(gripper.G2LeftGripper, settle_sec=0.3).grab()


async def test_gripper_set_position_deprecated(fake, monkeypatch):
    warned = []
    monkeypatch.setattr(gripper.LOGGER, "warning", lambda *args: warned.append(args))
    g = make(gripper.G2LeftGripper, settle_sec=0.3)
    for _ in range(2):
        assert await g.do_command({"command": "set_position", "position": 0.5}) == {"ok": True}
        assert fake.ee_moves[-1][1] == [gripper.OMNIPICKER_OPEN_RAD / 2]
    assert len(warned) == 1 and "SetPercentOpen" in warned[0][0]
    await make(gripper.G2LeftGripper, settle_sec=0.3).do_command({"command": "set_position", "position": 0.5})
    assert len(warned) == 2  # once per resource


async def test_gripper_inputs(fake):
    g = make(gripper.G2LeftGripper, settle_sec=0.3)
    fmt, data = await g.get_kinematics()
    model = json.loads(data)
    assert len(model["joints"]) == 1 and model["output_frames"] == ["tcp"]
    fake.gripper_position = -0.4
    assert await g.get_current_inputs() == [-0.4]
    fake.gripper_position = -2.0  # out of range readings clamp to the joint limits
    assert await g.get_current_inputs() == [gripper.OMNIPICKER_OPEN_RAD]
    await g.go_to_inputs([gripper.OMNIPICKER_OPEN_RAD / 2])
    assert fake.ee_moves[-1] == ("left_tool", [pytest.approx(gripper.OMNIPICKER_OPEN_RAD / 2)], [0.2])
    with pytest.raises(ValueError):
        await g.go_to_inputs([0.1, 0.2])


async def test_gripper_inputs_legacy_gdk(fake, monkeypatch):
    monkeypatch.delattr(fake_gdk, "Robot")
    g = make(gripper.G2LeftGripper, settle_sec=0.3)
    fake.gripper_position = 1.0  # legacy scale: 1 = closed
    assert await g.get_current_inputs() == [gripper.OMNIPICKER_CLOSED_RAD]


async def test_gripper_sides_legacy_gdk(fake, monkeypatch):
    monkeypatch.delattr(fake_gdk, "Robot")
    left = make(gripper.G2LeftGripper, settle_sec=0.3)
    right = make(gripper.G2RightGripper, settle_sec=0.3)
    await left.open()
    key, action = fake.direct_moves[-1]
    assert key == "gripper"
    assert set(action) == {"left_ee_state"}
    assert action["left_ee_state"]["joint_position"] == 0.0
    fake.gripper_effort = 20.0
    assert await right.grab() is True
    _, action = fake.direct_moves[-1]
    assert action["left_ee_state"]["joint_position"] == 0.0
    assert action["right_ee_state"]["joint_position"] == 1.0


async def test_arm_uses_robot_interface(fake):
    a = make(arm.G2LeftArm)
    await a.get_joint_positions()
    assert "Robot" in gdk_mod._interfaces and "RobotBody" not in gdk_mod._interfaces


async def test_arm_legacy_gdk(fake, monkeypatch):
    monkeypatch.delattr(fake_gdk, "Robot")
    a = make(arm.G2LeftArm)
    await a.get_joint_positions()
    assert "RobotBody" in gdk_mod._interfaces


# --- cameras ---


async def test_camera_rgb_and_bgr(fake):
    fake.images[fake_gdk.CameraType.kHeadColor] = fake_gdk.image(8, 8, bytes([255, 0, 0]) * 64, color_format="BGR")
    c = make(camera.G2Camera, camera="head_color")
    images, meta = await c.get_images()
    assert images[0].mime_type == CameraMimeType.JPEG
    px = Image.open(io.BytesIO(images[0].data)).convert("RGB").getpixel((0, 0))
    assert px[2] > 200 and px[0] < 60  # BGR blue stays blue
    assert meta.captured_at.ToNanoseconds() == 1_700_000_000_000_000_000


async def test_camera_jpeg_passthrough(fake):
    fake.images[fake_gdk.CameraType.kHandLeftColor] = fake_gdk.image(1, 1, b"\xff\xd8jpeg", encoding="JPEG")
    c = make(camera.G2Camera, camera="hand_left")
    images, _ = await c.get_images()
    assert images[0].data == b"\xff\xd8jpeg"


async def test_camera_depth(fake):
    mm = [100, 200, 300, 65535, 0, 7]
    fake.images[fake_gdk.CameraType.kHeadDepth] = fake_gdk.image(3, 2, struct.pack("<6H", *mm), color_format="GRAY16", bit_depth=16)
    c = make(camera.G2Camera, camera="head_depth")
    images, _ = await c.get_images()
    assert images[0].mime_type == CameraMimeType.VIAM_RAW_DEPTH
    assert ViamImage(images[0].data, CameraMimeType.VIAM_RAW_DEPTH).bytes_to_depth_array() == [mm[:3], mm[3:]]


async def test_camera_gdk_enum_encodings(fake):
    # The real GDK's encoding and color_format are pybind enums: str() is "Encoding.JPEG".
    Encoding = enum.Enum("Encoding", "UNCOMPRESSED JPEG PNG")
    ColorFormat = enum.Enum("ColorFormat", "RGB BGR GRAY8")
    fake.images[fake_gdk.CameraType.kHeadColor] = fake_gdk.image(1, 1, b"\xff\xd8jpeg", encoding=Encoding.JPEG)
    images, _ = await make(camera.G2Camera, camera="head_color").get_images()
    assert images[0].data == b"\xff\xd8jpeg"
    fake.images[fake_gdk.CameraType.kHeadColor] = fake_gdk.image(
        2, 2, bytes([0, 0, 255]) * 4, encoding=Encoding.UNCOMPRESSED, color_format=ColorFormat.RGB
    )
    fake.images[fake_gdk.CameraType.kHeadColor].timestamp_ns = 19_810_856_898_744  # monotonic, not epoch
    images, meta = await make(camera.G2Camera, camera="head_color").get_images()
    assert images[0].mime_type == CameraMimeType.JPEG
    assert not meta.HasField("captured_at")


async def test_camera_head_rgbd(fake):
    # One physical head camera: color and depth in one get_images, and a colored point cloud.
    fake.images[fake_gdk.CameraType.kHeadColor] = fake_gdk.image(3, 2, bytes([10, 20, 30]) * 6)
    mm = [1000, 0, 2000, 1000, 1000, 1000]
    fake.images[fake_gdk.CameraType.kHeadDepth] = fake_gdk.image(3, 2, struct.pack("<6H", *mm), color_format="GRAY16", bit_depth=16)
    c = make(camera.G2Camera, camera="head", pcd_stride=1)
    images, _ = await c.get_images()
    assert [i.name for i in images] == ["head_color", "head_depth"]
    assert [i.mime_type for i in images] == [CameraMimeType.JPEG, CameraMimeType.VIAM_RAW_DEPTH]
    only_depth, _ = await c.get_images(filter_source_names=["head_depth"])
    assert [i.name for i in only_depth] == ["head_depth"]

    data, mime = await c.get_point_cloud()
    assert mime == CameraMimeType.PCD
    header, body = data.split(b"DATA binary\n")
    assert b"FIELDS x y z rgb" in header and b"POINTS 5" in header  # the zero-depth pixel is dropped
    x, y, z, rgb = struct.unpack("<fffI", body[:16])
    assert (x, y, z) == pytest.approx(((0 - 1.0) * 1.0 / 100, (0 - 0.5) * 1.0 / 100, 1.0))
    assert rgb == (10 << 16) | (20 << 8) | 30
    props = await c.get_properties()
    assert props.supports_pcd and props.intrinsic_parameters.focal_x_px == 100.0


async def test_camera_retries_intrinsics_the_gdk_did_not_have_yet(fake, monkeypatch):
    # Right after the GDK starts it can answer get_camera_intrinsic with nothing; the camera must ask
    # again later instead of keeping that, or it has no point cloud until it is reconfigured.
    fake.images[fake_gdk.CameraType.kHeadDepth] = fake_gdk.image(1, 1, struct.pack("<H", 1000), color_format="GRAY16", bit_depth=16)
    real = fake_gdk.Camera.get_camera_intrinsic
    monkeypatch.setattr(fake_gdk.Camera, "get_camera_intrinsic", lambda self, t: SimpleNamespace(intrinsic=[], distortion=[]))
    c = make(camera.G2Camera, camera="head_depth", pcd_stride=1)
    with pytest.raises(RuntimeError, match="no intrinsics"):
        await c.get_point_cloud()
    monkeypatch.setattr(fake_gdk.Camera, "get_camera_intrinsic", real)
    _, mime = await c.get_point_cloud()
    assert mime == CameraMimeType.PCD


def test_distorted_coords():
    k = (100.0, 100.0, 50.0, 40.0)
    # No distortion: every pixel samples itself, for both models.
    for fisheye in (False, True):
        mx, my = camera.distorted_coords(100, 80, k, [0.0] * 8, fisheye)
        u, v = np.meshgrid(np.arange(100), np.arange(80))
        if fisheye:  # an undistorted fisheye with zero k is still equidistant: r_d = atan(r)
            r = np.hypot((u - 50) / 100, (v - 40) / 100)
            expect = np.divide(np.arctan(r), r, out=np.ones_like(r), where=r > 0)
            assert np.allclose(mx, 50 + (u - 50) * expect) and np.allclose(my, 40 + (v - 40) * expect)
        else:
            assert np.allclose(mx, u) and np.allclose(my, v)
    # Rational model, one known pixel: x = 0.5, y = 0 with k1 = 0.1, k4 = 0.2.
    mx, my = camera.distorted_coords(101, 80, k, [0.1, 0, 0, 0, 0, 0.2, 0, 0], False)
    assert mx[40, 100] == pytest.approx(50 + 100 * 0.5 * (1 + 0.1 * 0.25) / (1 + 0.2 * 0.25))
    # Kannala-Brandt reads k1..k4 from slots 0, 1, 4, 5: theta_d = theta (1 + k1 theta^2 + ... + k4 theta^8).
    d = [0.1, -0.05, 9.0, 9.0, 0.01, -0.002, 9.0, 9.0]  # p1, p2, k5, k6 slots must be ignored
    mx, _ = camera.distorted_coords(101, 80, k, d, True)
    th = math.atan(0.5)
    th_d = th * (1 + 0.1 * th**2 - 0.05 * th**4 + 0.01 * th**6 - 0.002 * th**8)
    assert mx[40, 100] == pytest.approx(50 + 100 * th_d)


async def test_camera_undistort(fake, monkeypatch):
    # A fisheye frame with a bright square at the center: undistorting keeps the center pixel where it is,
    # returns JPEG of the same size, and leaves pixels that map outside the raw image black.
    raw = np.zeros((60, 80, 3), dtype=np.uint8)
    raw[25:35, 35:45] = 255
    fake.images[fake_gdk.CameraType.kHeadLeftFisheye] = fake_gdk.image(80, 60, raw.tobytes())
    monkeypatch.setattr(
        fake_gdk.Camera,
        "get_camera_intrinsic",
        lambda self, t: SimpleNamespace(intrinsic=[20.0, 20.0, 40.0, 30.0], distortion=[0.1, -0.05, 0, 0, 0.01, -0.002, 0, 0]),
    )
    c = make(camera.G2Camera, camera="head_left_fisheye", undistort=True)
    images, _ = await c.get_images()
    assert images[0].mime_type == CameraMimeType.JPEG
    out = np.asarray(Image.open(io.BytesIO(images[0].data)).convert("RGB"))
    assert out.shape == raw.shape
    assert out[30, 40].min() > 200  # center stays
    assert out[0, 0].max() < 30  # a corner of a 127-degree pinhole view lies outside a 20 px focal-length fisheye
    # Depth streams are never resampled.
    mm = [100, 200, 300, 400]
    fake.images[fake_gdk.CameraType.kHeadDepth] = fake_gdk.image(2, 2, struct.pack("<4H", *mm), color_format="GRAY16", bit_depth=16)
    images, _ = await make(camera.G2Camera, camera="head_depth", undistort=True).get_images()
    assert ViamImage(images[0].data, CameraMimeType.VIAM_RAW_DEPTH).bytes_to_depth_array() == [mm[:2], mm[2:]]


async def test_camera_rejects_unknown():
    with pytest.raises(ValueError):
        camera.G2Camera.validate_config(cfg(camera="nope"))


# --- lidar ---


async def test_lidar_pcd(fake):
    nan = float("nan")
    fake.cloud = fake_gdk.cloud([(1, 2, 3, 9), (nan, 0, 0, 0), (4, 5, 6, 7)])
    lid = make(lidar.G2Lidar, lidar="front")
    data, mime = await lid.get_point_cloud()
    assert mime == CameraMimeType.PCD
    header, body = data.split(b"DATA binary\n")
    assert b"POINTS 2" in header and b"FIELDS x y z intensity" in header
    assert struct.unpack("<8f", body) == (1, 2, 3, 9, 4, 5, 6, 7)


def _pcd_xyz(data: bytes) -> list:
    header, body = data.split(b"DATA binary\n")
    k = len(header.split(b"FIELDS ")[1].split(b"\n")[0].split())
    vals = struct.unpack(f"<{len(body) // 4}f", body)
    return [tuple(round(v, 4) for v in vals[i : i + 3]) for i in range(0, len(vals), k)]


async def test_lidar_crop_keeps_the_callers_height_band_and_range(fake):
    # Mounted 0.3 m up and level: heights are the lidar's z plus 0.3.
    fake.cloud = fake_gdk.cloud([(1, 0, 0, 1), (1, 0, 2, 1), (1, 0, -0.25, 1), (12, 0, 0, 1), (0.2, 0, 0, 1)])
    lid = make(lidar.G2Lidar, lidar="front")
    crop = {"z_min": 0.15, "z_max": 2.0, "min_range": 0.5, "max_range": 10.0, "mount": {"z": 0.3}}
    data, mime = await lid.get_point_cloud(extra={"crop": crop})
    assert mime == CameraMimeType.PCD
    # Floor (0.05 m), above 2 m (2.3 m), past 10 m and inside 0.5 m are dropped; the rest come back unmoved.
    assert _pcd_xyz(data) == [(1.0, 0.0, 0.0)]
    whole, _ = await lid.get_point_cloud()
    assert len(_pcd_xyz(whole)) == 5
    unrelated, _ = await lid.get_point_cloud(extra={"something_else": 1})
    assert len(_pcd_xyz(unrelated)) == 5


async def test_lidar_crop_turns_points_as_nav_stack_mounts_do(fake):
    # Rz(theta) @ Ry(pitch) @ Rx(roll), then the offset; positive pitch tilts the lidar's +x down.
    # Pitched 90 degrees, the lidar's +x points at the floor and its +z points forward.
    fake.cloud = fake_gdk.cloud([(1, 0, 0, 1), (0, 0, 2, 1)])
    lid = make(lidar.G2Lidar, lidar="front")
    down = {"z_min": 0.15, "z_max": 2.0, "mount": {"z": 0.3, "pitch": math.pi / 2}}
    data, _ = await lid.get_point_cloud(extra={"crop": down})
    assert _pcd_xyz(data) == [(0.0, 0.0, 2.0)]  # 2 m ahead at 0.3 m; the other is 0.7 m under the floor

    # Turned around and 1 m forward of the base: 2 m ahead of the lidar is 1 m behind the base.
    fake.cloud = fake_gdk.cloud([(2, 0, 0, 1), (3, 0, 0, 1)])
    back = {"max_range": 1.5, "mount": {"x": 1.0, "theta": math.pi}}
    data, _ = await lid.get_point_cloud(extra={"crop": back})
    assert _pcd_xyz(data) == [(2.0, 0.0, 0.0)]

    # Rolled 90 degrees: the lidar's +y points up.
    fake.cloud = fake_gdk.cloud([(0, 1, 0, 1), (0, -1, 0, 1)])
    up = {"z_min": 0.5, "mount": {"roll": math.pi / 2}}
    data, _ = await lid.get_point_cloud(extra={"crop": up})
    assert _pcd_xyz(data) == [(0.0, 1.0, 0.0)]


async def test_lidar_crop_drops_the_robot_itself(fake):
    # A 0.6 x 0.4 m robot: its own arm 0.2 m ahead and 0.15 m left is inside; a wall 1 m ahead is not.
    fake.cloud = fake_gdk.cloud([(0.2, 0.15, 0.5, 1), (1.0, 0.0, 0.5, 1), (0.2, 0.25, 0.5, 1)])
    lid = make(lidar.G2Lidar, lidar="front")
    box = {"footprint": {"length": 0.6, "width": 0.4}}
    data, _ = await lid.get_point_cloud(extra={"crop": box})
    assert _pcd_xyz(data) == [(1.0, 0.0, 0.5), (0.2, 0.25, 0.5)]
    disk = {"footprint": {"radius": 0.3}}
    data, _ = await lid.get_point_cloud(extra={"crop": disk})
    assert _pcd_xyz(data) == [(1.0, 0.0, 0.5), (0.2, 0.25, 0.5)]


@pytest.mark.parametrize(
    "crop, message",
    [
        ("0.15", "must be an object"),
        ({"z_min": "low"}, "z_min must be a number"),
        ({"z_min": 2.0, "z_max": 0.15}, "is above z_max"),
        ({"max_range": 0}, "max_range > 0"),
        ({"mount": [0, 0, 0.3]}, "mount must be an object"),
        ({"mount": {"pitch": "down"}}, "mount.pitch must be a number"),
        ({"footprint": 0.6}, "footprint must be an object"),
        ({"footprint": {"length": -1}}, "must not be negative"),
    ],
)
async def test_lidar_crop_says_what_is_wrong(fake, crop, message):
    fake.cloud = fake_gdk.cloud([(1, 0, 0, 1)])
    lid = make(lidar.G2Lidar, lidar="front")
    with pytest.raises(ValueError, match=message):
        await lid.get_point_cloud(extra={"crop": crop})


async def test_lidar_info_reports_the_sweep_time_and_noise_tags(fake):
    t0 = 1_796_745_006_300_000_000.0
    pts = [(1, 0, 0, 10, 0, t0), (2, 0, 0, 10, 0, t0 + 40e6), (3, 0, 0, 10, 1, t0 + 99e6), (4, 0, 0, 10, 16, t0 + 50e6)]
    fake.cloud = fake_gdk.livox_cloud(pts)
    lid = make(lidar.G2Lidar, lidar="front")
    info = await lid.do_command({"command": "info"})
    assert info["fields"] == ["x", "y", "z", "reflectivity", "tag", "timestamp"]
    assert info["point_time_span"] == pytest.approx(99e6)
    assert info["tag_counts"] == {"0": 2, "1": 1, "16": 1}
    data, _ = await lid.get_point_cloud(extra={"crop": {"max_range": 2.5}})
    assert _pcd_xyz(data) == [(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)]


async def test_lidar_unknown_command_says_not_implemented(fake):
    # nav-stack's SLAM asks for get_laser_scan and switches to point clouds only when the error says so.
    lid = make(lidar.G2Lidar, lidar="front")
    with pytest.raises(NotImplementedError, match="not implemented"):
        await lid.do_command({"command": "get_laser_scan"})


async def test_lidar_images(fake):
    import io

    from PIL import Image

    # a ring of points 5 m out at mixed heights, plus one straight ahead
    pts = [(5 * math.cos(a), 5 * math.sin(a), 0.1 * (i % 10), 1) for i, a in enumerate(np.linspace(0, 2 * math.pi, 400))]
    pts.append((3.0, 0.0, 1.0, 1))
    fake.cloud = fake_gdk.cloud(pts)
    lid = make(lidar.G2Lidar, lidar="front", image_size_px=200, image_range_m=10)
    images, _ = await lid.get_images()
    assert [i.name for i in images] == ["front-top", "front-panorama"]
    top = Image.open(io.BytesIO(images[0].data))
    pano = Image.open(io.BytesIO(images[1].data))
    assert top.size == (200, 200) and pano.size == (200, 50)
    arr = np.asarray(top).astype(int)
    # the point 3 m ahead lands 30 px above the center (10 m range over 100 px)
    assert arr[100 - 30, 100].sum() > 100
    assert arr[20, 20].sum() < 60  # corners outside the ring stay dark
    only, _ = await lid.get_images(filter_source_names=["front-panorama"])
    assert [i.name for i in only] == ["front-panorama"]
    props = await lid.get_properties()
    assert props.supports_pcd


async def test_lidar_images_empty_cloud(fake):
    fake.cloud = fake_gdk.cloud([])
    images, _ = await make(lidar.G2Lidar).get_images()
    assert len(images) == 2


# --- movement sensor ---


def _odom(x=0.0, y=0.0, yaw=0.0):
    from types import SimpleNamespace as N

    q = N(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return N(
        pose=N(pose=N(position=N(x=x, y=y, z=0.0), orientation=q)),
        twist=N(twist=N(linear=N(x=0.5, y=0.2, z=0.0), angular=N(x=0.0, y=0.0, z=0.1))),
        is_stationary=False,
        is_sliping=True,
        loc_confidence=90,
    )


async def test_movement_sensor(fake):
    fake.odom = _odom(1.0, 2.0, math.radians(45))
    s = make(movement_sensor.G2MovementSensor, odometry=True)
    o = await s.get_orientation()
    assert (o.o_z, o.theta) == pytest.approx((1.0, 45.0))
    # The odometry's x forward, y left becomes Viam's y forward, x right.
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == pytest.approx((-0.2, 0.5, 0.0))
    assert (await s.get_angular_velocity()).z == pytest.approx(math.degrees(1.0))
    r = await s.get_readings()
    assert r["position_meters"] == {"x": 1.0, "y": 2.0, "z": 0.0}
    assert r["linear_velocity"].y == pytest.approx(0.5)
    assert r["loc_confidence"] == 90
    assert r["is_slipping"] is True


async def test_movement_sensor_without_slam(fake):
    # The default without AgiBot's SLAM or an odom frame: the base's commanded velocity and
    # the IMU's turn rate, and no heading.
    fake.odom = _odom(1.0, 2.0, 0.0)
    s = make(movement_sensor.G2MovementSensor)
    props = await s.get_properties()
    assert props.orientation_supported and props.linear_velocity_supported
    with pytest.raises(RuntimeError, match="odom frame"):
        await s.get_orientation()
    r = await s.get_readings()
    assert "position_meters" not in r and "orientation" not in r
    assert r["linear_velocity"].y == 0.0
    assert r["linear_velocity_source"] == "commanded"
    assert r["angular_velocity"].z == pytest.approx(math.degrees(1.0))
    assert r["angular_velocity_source"] == "imu"


def _straight(forward, left, yaw):
    """An odom path: driving at a fixed heading with a robot-frame velocity."""
    vx = forward * math.cos(yaw) - left * math.sin(yaw)
    vy = forward * math.sin(yaw) + left * math.cos(yaw)
    return lambda t: (1.0 + vx * t, 2.0 + vy * t, yaw)


async def test_movement_sensor_tf_odometry(fake):
    # Facing odom's +y, driving 0.3 m/s forward and 0.1 m/s to the left: Viam's convention
    # has forward on y and right on x, whichever way the robot faces in odom.
    fake.odom_path = _straight(0.3, 0.1, math.radians(90))
    base._record_twist(0.05, 0.0, 0.0)  # Ignored: the odometry is measured.
    s = make(movement_sensor.G2MovementSensor)
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == pytest.approx((-0.1, 0.3, 0.0), abs=1e-6)
    r = await s.get_readings()
    assert r["linear_velocity_source"] == "tf" and r["angular_velocity_source"] == "tf"
    assert r["linear_velocity"].y == pytest.approx(0.3, abs=1e-6)
    # Not turning, though the fake IMU reads 1 rad/s: the turn rate is the odometry's too.
    assert r["angular_velocity"].z == pytest.approx(0.0, abs=1e-6)
    # The heading is the odometry's, counterclockwise, as a rotation about z.
    o = await s.get_orientation()
    assert (o.o_x, o.o_y, o.o_z, o.theta) == pytest.approx((0.0, 0.0, 1.0, 90.0))
    # It stays out of the readings: nav-stack would take its degrees for radians.
    assert "orientation" not in r
    # Spinning in place: no linear velocity, and the turn rate.
    fake.odom_path = lambda t: (1.0, 2.0, 0.5 * t)
    v = await s.get_linear_velocity()
    assert (v.x, v.y) == pytest.approx((0.0, 0.0), abs=1e-6)
    w = await s.get_angular_velocity()
    assert (w.x, w.y, w.z) == pytest.approx((0.0, 0.0, math.degrees(0.5)), abs=1e-3)
    odom = await s.do_command({"command": "tf_odom"})
    assert odom["yaw_rate_deg_per_sec"] == pytest.approx(math.degrees(0.5), abs=1e-3)
    assert odom["x_m"] == pytest.approx(1.0) and odom["age_s"] < 1.0


def test_robot_in_odom_inverts_the_stored_transform():
    from types import SimpleNamespace as N

    def transform(x, y, yaw_deg):
        h = math.radians(yaw_deg) / 2
        return N(translation=N(x=x, y=y, z=0.0), rotation=N(x=0.0, y=0.0, z=math.sin(h), w=math.cos(h)))

    # G2-Genie after a 9.8 deg counterclockwise turn in place: the stored transform read -9.8 deg.
    x, y, yaw = movement_sensor._robot_in_odom(transform(0.0, 0.0, -9.8))
    assert (x, y, math.degrees(yaw)) == pytest.approx((0.0, 0.0, 9.8))
    # At (1, 2) facing odom's +y: odom's origin is 2 m behind the robot and 1 m to its left.
    x, y, yaw = movement_sensor._robot_in_odom(transform(-2.0, 1.0, -90.0))
    assert (x, y, math.degrees(yaw)) == pytest.approx((1.0, 2.0, 90.0))


async def test_movement_sensor_tf_odometry_falls_back(fake):
    base._record_twist(0.25, 0.0, 0.0)
    s = make(movement_sensor.G2MovementSensor)

    async def sources():
        r = await s.get_readings()
        return r["linear_velocity_source"], r["angular_velocity_source"]

    # Missing, stale, or reset (a jump): the commanded velocity and the IMU's turn rate instead.
    fake.odom_path = None
    r = await s.get_readings()
    assert r["linear_velocity_source"] == "commanded" and r["linear_velocity"].y == pytest.approx(0.25)
    assert r["angular_velocity_source"] == "imu" and r["angular_velocity"].z == pytest.approx(math.degrees(1.0))
    fake.odom_path = _straight(0.3, 0.0, 0.0)
    fake.tf_lag_s = 2.0
    assert await sources() == ("commanded", "imu")
    with pytest.raises(RuntimeError, match="odom frame"):
        await s.get_orientation()
    fake.tf_lag_s = 0.0
    assert await sources() == ("tf", "tf")
    start = time.time()
    fake.odom_path = lambda t: (0.0, 0.0, 0.0) if t < start - 0.1 else (5.0, 0.0, 0.0)
    assert await sources() == ("commanded", "imu")
    with pytest.raises(RuntimeError, match="reset"):
        await s.do_command({"command": "tf_odom"})
    # A reset that only turns the heading.
    fake.odom_path = lambda t: (0.0, 0.0, 0.0) if t < start - 0.1 else (0.0, 0.0, math.radians(60))
    assert await sources() == ("commanded", "imu")
    with pytest.raises(RuntimeError, match="deg/s"):
        await s.do_command({"command": "tf_odom"})


async def test_movement_sensor_chassis_imu_axes(fake):
    # The chassis IMU is z-down: a counterclockwise turn and gravity both read positive up on z,
    # as Viam expects. Every IMU reports g; the sensor gives m/s². Other IMUs keep their axes.
    fake.odom_path = _straight(0.0, 0.0, 0.0)  # Ignored: angular_velocity is imu.
    s = make(movement_sensor.G2MovementSensor, angular_velocity="imu")
    assert (await s.get_angular_velocity()).z == pytest.approx(math.degrees(1.0))
    a = await s.get_linear_acceleration()
    assert (a.x, a.y, a.z) == pytest.approx((0.0, 0.0, movement_sensor.STANDARD_GRAVITY))
    raw = await s.do_command({"command": "imu"})
    assert raw["imu"]["angular_velocity"]["z"] == -1.0
    front = make(movement_sensor.G2MovementSensor, imu="front", angular_velocity="imu")
    assert (await front.get_angular_velocity()).z == pytest.approx(math.degrees(1.0))
    assert (await front.get_linear_acceleration()).z == pytest.approx(movement_sensor.STANDARD_GRAVITY)
    raw = await s.do_command({"command": "imu", "imu": "front"})
    assert raw["imu"]["linear_acceleration"]["z"] == 1.0
    # x and y: the IMU's forward x and right y become Viam's y and x.
    assert movement_sensor._chassis_imu_to_viam(1.0, 2.0, 3.0) == (2.0, 1.0, -3.0)


async def test_movement_sensor_imu_only(fake):
    fake.odom_path = _straight(0.3, 0.0, 0.0)
    s = make(movement_sensor.G2MovementSensor, linear_velocity="none", angular_velocity="imu")
    assert not (await s.get_properties()).linear_velocity_supported
    with pytest.raises(NotImplementedError, match="none"):
        await s.get_linear_velocity()
    r = await s.get_readings()
    assert "linear_velocity" not in r and r["angular_velocity_source"] == "imu"
    assert r["angular_velocity"].z == pytest.approx(math.degrees(1.0))


async def test_movement_sensor_slam_odometry_wins(fake):
    fake.odom = _odom()
    fake.odom_path = _straight(0.3, 0.0, 0.0)
    base._record_twist(0.4, 0.0, 0.0)
    s = make(movement_sensor.G2MovementSensor, odometry=True)
    assert (await s.get_linear_velocity()).y == pytest.approx(0.5)
    assert "linear_velocity_source" not in await s.get_readings()


async def test_movement_sensor_commanded_velocity(fake, monkeypatch):
    from viam.components.base import Vector3

    b = make(base.G2Base)
    b.velocity_period_s = 0.01
    fake.odom_path = _straight(0.5, 0.0, 0.0)  # Ignored: linear_velocity is commanded.
    s = make(movement_sensor.G2MovementSensor, linear_velocity="commanded")
    props = await s.get_properties()
    assert props.linear_velocity_supported and props.angular_velocity_supported
    assert props.orientation_supported and not props.position_supported
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == (0.0, 0.0, 0.0)
    # Viam's convention both ways: set_velocity 300 mm/s forward (y), 100 mm/s right (x)
    # reads back as 0.3 m/s on y and 0.1 m/s on x.
    await b.set_velocity(Vector3(x=100, y=300, z=0), Vector3(x=0, y=0, z=30))
    await asyncio.sleep(0.03)
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == pytest.approx((0.1, 0.3, 0.0))
    r = await s.get_readings()
    assert r["linear_velocity"].y == pytest.approx(0.3)
    # Turn rate is still measured, by the odometry, not the commanded 30 deg/s.
    assert r["angular_velocity"].z == pytest.approx(0.0, abs=1e-6)
    assert r["angular_velocity_source"] == "tf"
    await b.stop()
    v = await s.get_linear_velocity()
    assert (v.x, v.y) == (0.0, 0.0)
    # A twist nobody has re-sent for a while is no longer driving the chassis.
    base._record_twist(0.4, 0.0, 0.0)
    assert (await s.get_linear_velocity()).y == pytest.approx(0.4)
    monkeypatch.setattr(base, "_sent_at", base._sent_at - base.TWIST_MAX_AGE_S - 0.1)
    assert (await s.get_linear_velocity()).y == 0.0


async def test_movement_sensor_commanded_velocity_without_imu(fake, monkeypatch):
    def no_imu(self, imu_type, timeout):
        return None

    monkeypatch.setattr(fake_gdk.Imu, "get_latest_imu", no_imu)
    base._record_twist(0.25, 0.0, 0.0)
    s = make(movement_sensor.G2MovementSensor, timeout_ms=1)
    r = await s.get_readings()
    assert r["linear_velocity"].y == pytest.approx(0.25)
    assert "imu_error" in r


def test_movement_sensor_config():
    with pytest.raises(ValueError, match="leave out linear_velocity"):
        movement_sensor.G2MovementSensor.validate_config(cfg(odometry=True, linear_velocity="tf"))
    with pytest.raises(ValueError, match="linear_velocity must be one of"):
        movement_sensor.G2MovementSensor.validate_config(cfg(linear_velocity="wheels"))
    with pytest.raises(ValueError, match="angular_velocity must be one of"):
        movement_sensor.G2MovementSensor.validate_config(cfg(angular_velocity="gyro"))
    movement_sensor.G2MovementSensor.validate_config(cfg(odometry=True, angular_velocity="imu"))


async def test_power_sensor(fake):
    s = make(power_sensor.G2PowerSensor)
    assert await s.get_voltage() == (49.5, False)
    assert await s.get_current() == (4.0, False)
    assert await s.get_power() == pytest.approx(198.0)
    r = await s.get_readings()
    assert r["battery_percent"] == pytest.approx(73.0)
    assert r["charging"] is True and r["charger_plugged_in"] is True
    assert r["charger_input_watts"] == pytest.approx(740.0)
    assert "chassis" in await s.do_command({"command": "raw"})
    assert await s.get_battery_percent() == (pytest.approx(73.0), True)
    props = await s.get_properties()
    assert props.is_battery_percent_supported and props.is_charging_supported


async def test_ultrasonic_sensor(fake):
    assert await make(ultrasonic.G2Ultrasonic, id=0).get_readings() == {"distance": pytest.approx(0.596), "fault": 0}
    assert await make(ultrasonic.G2Ultrasonic, id=5).get_readings() == {"distance": None, "fault": 0}  # no echo
    fake.uss_fault = 3
    assert await make(ultrasonic.G2Ultrasonic, id=7).get_readings() == {"distance": None, "fault": 3}
    with pytest.raises(ValueError, match="no ultrasonic radar with id 9"):
        await make(ultrasonic.G2Ultrasonic, id=9).get_readings()
    for bad in ({}, {"id": -1}, {"id": 1.5}, {"id": "2"}, {"id": True}):
        with pytest.raises(ValueError, match="id must be"):
            ultrasonic.G2Ultrasonic.validate_config(cfg(**bad))


async def test_ultrasonic_camera_is_one_point_out_along_z(fake):
    cam = make(ultrasonic.G2UltrasonicCamera, id=0)
    data, mime = await cam.get_point_cloud()
    assert mime == CameraMimeType.PCD
    assert _pcd_xyz(data) == [(0.0, 0.0, 0.596)]
    data, _ = await make(ultrasonic.G2UltrasonicCamera, id=5).get_point_cloud()
    assert b"POINTS 0\n" in data and _pcd_xyz(data) == []
    assert (await cam.get_properties()).supports_pcd


async def test_power_sensor_serves_battery_rpcs():
    from viam.components.power_sensor import PowerSensor
    from viam.resource.registry import Registry

    service = Registry._APIS[PowerSensor.API].rpc_service
    paths = service.__mapping__(service(None))
    assert "/viam.component.powersensor.v1.PowerSensorService/GetBatteryPercent" in paths
    assert "/viam.component.powersensor.v1.PowerSensorService/GetProperties" in paths


# --- base ---


async def test_base_move_straight_and_spin(fake):
    b = make(base.G2Base)
    b.velocity_period_s = 0.01
    t0 = time.monotonic()
    await b.move_straight(100, 500)  # 0.2 s at 0.5 m/s
    assert 0.18 < time.monotonic() - t0 < 0.5
    assert fake.pnc_requests == []  # no AgiBot navigation
    assert (0.5, 0.0, 0.0) in fake.twists
    assert fake.twists[-1] == (0.0, 0.0, 0.0)
    assert not await b.is_moving()
    await b.move_straight(-50, 250)  # backwards
    assert (-0.25, 0.0, 0.0) in fake.twists
    await b.spin(-9, 45)  # clockwise, 0.2 s
    assert fake.twists[-1] == (0.0, 0.0, 0.0)
    assert any(t == pytest.approx((0.0, 0.0, -math.radians(45))) for t in fake.twists)
    assert fake.pnc_requests == []
    assert fake.ignored_twists == []


async def test_base_set_velocity_and_power(fake):
    from viam.components.base import Vector3

    b = make(base.G2Base)
    b.velocity_period_s = 0.01
    await b.set_velocity(Vector3(x=100, y=300, z=0), Vector3(x=0, y=0, z=30))
    assert fake.chassis_control == [base.DEFAULT_CONTROL_MODE]
    await asyncio.sleep(0.05)
    assert len(fake.twists) > 2
    assert fake.twists[-1] == pytest.approx((0.3, -0.1, math.radians(30)))
    assert await b.is_moving()
    await b.set_power(Vector3(x=0, y=-2, z=0), Vector3(x=0, y=0, z=0.5))
    assert fake.twists[-1] == pytest.approx((-0.5, 0.0, math.radians(30)))
    assert fake.chassis_control == [base.DEFAULT_CONTROL_MODE]
    await b.stop()
    assert fake.twists[-1] == (0.0, 0.0, 0.0)
    n = len(fake.twists)
    await asyncio.sleep(0.05)
    assert len(fake.twists) == n
    assert not await b.is_moving()
    # A drive from rest keeps the control task that is still running...
    await b.set_velocity(Vector3(x=0, y=-200, z=0), Vector3(x=0, y=0, z=0))
    assert fake.twists[-1] == pytest.approx((-0.2, 0.0, 0.0))
    assert fake.chassis_control == [base.DEFAULT_CONTROL_MODE]
    await b.stop()
    # ...and asks again once something else ended it.
    fake.task["state"] = 7
    await b.set_velocity(Vector3(x=0, y=200, z=0), Vector3(x=0, y=0, z=0))
    assert fake.chassis_control == [base.DEFAULT_CONTROL_MODE] * 2
    assert fake.twists[-1] == pytest.approx((0.2, 0.0, 0.0))
    await b.stop()
    assert fake.ignored_twists == []


async def test_base_repeated_set_velocity_keeps_chassis_control(fake):
    # nav-stack-ui re-sends set_velocity every 200 ms while a key is held.
    from viam.components.base import Vector3

    b = make(base.G2Base)
    b.velocity_period_s = 0.005
    for _ in range(3):
        await b.set_velocity(Vector3(x=0, y=150, z=0), Vector3(x=0, y=0, z=0))
        await asyncio.sleep(0.02)
    assert fake.task["task_id"] == fake.control_task_id and fake.task["state"] == 2
    assert fake.ignored_twists == []
    await b.set_velocity(Vector3(x=0, y=0, z=0), Vector3(x=0, y=0, z=0))
    assert fake.twists[-1] == (0.0, 0.0, 0.0)
    assert not await b.is_moving()
    await b.set_velocity(Vector3(x=0, y=150, z=0), Vector3(x=0, y=0, z=0))
    assert fake.twists[-1] == pytest.approx((0.15, 0.0, 0.0))
    await b.stop()
    assert fake.twists[-1] == (0.0, 0.0, 0.0)
    assert fake.ignored_twists == []


async def test_base_stop_lands_after_slow_twist(fake, monkeypatch):
    from viam.components.base import Vector3

    orig = fake_gdk.Pnc.move_chassis

    def slow_move_chassis(self, twist):
        if twist.linear.x != 0:
            time.sleep(0.05)
        orig(self, twist)

    monkeypatch.setattr(fake_gdk.Pnc, "move_chassis", slow_move_chassis)
    b = make(base.G2Base)
    b.velocity_period_s = 0.001
    await b.set_velocity(Vector3(x=0, y=100, z=0), Vector3(x=0, y=0, z=0))
    await asyncio.sleep(0.01)
    await b.stop()
    await asyncio.sleep(0.1)
    assert fake.twists[-1] == (0.0, 0.0, 0.0)


async def test_base_stop_interrupts_move_straight(fake):
    b = make(base.G2Base)
    b.velocity_period_s = 0.01
    t = asyncio.create_task(b.move_straight(1000, 100))
    await asyncio.sleep(0.1)
    assert await b.is_moving()
    await b.stop()
    with pytest.raises(RuntimeError, match="interrupted"):
        await t
    assert fake.twists[-1] == (0.0, 0.0, 0.0)
    assert not await b.is_moving()


# --- generic ---


async def test_g2_commands(fake):
    g = make(g2.G2)
    st = await g.do_command({"command": "status"})
    assert st["motion_control"]["mode_name"] == "servo"
    assert st["whole_body"]["chassis_error"] == 0
    r = await g.do_command({"command": "joint_control", "joint_names": [fake_gdk.HEAD[0]], "positions_rad": [0.2]})
    assert r["ok"] is True
    assert fake.joints[fake_gdk.HEAD[0]] == 0.2
    assert (await g.do_command({"command": "maps"}))["count"] == 1
    cleared = await g.do_command({"command": "clear_errors", "hal": True, "control_mode": 1})
    # The real GDK raises when there is no motion-control error; the other steps still run.
    assert cleared["motion_control"]["ok"] is False
    assert cleared["hal"]["ok"] is True and cleared["control_mode"]["ok"] is True
    assert fake.cleared == ["motion_control", "hal", "mode1"]
    assert (await g.do_command({"command": "slam_state"}))["message"] == "localized"
    res = await g.do_command({"command": "relative_move", "x_m": 1.0})
    assert res["state_name"] == "success"


def _mat_inv(m):
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [t[0]], r[1] + [t[1]], r[2] + [t[2]], [0, 0, 0, 1]]


def test_fragment_head_frame_matches_urdf():
    import sys

    sys.path.insert(0, os.path.join(ROOT, "tools"))
    from extract_chain import extract

    # The body ends at arm_base_link; the head chain starts at body_link5.
    src = os.path.join(ROOT, "third_party", "genie_sim", "G2_crsB_omnipicker.urdf")
    to_arm = Chain(extract(src, "body_link5", "arm_base_link", "a").encode()).forward([])
    rel = _mat_inv(to_arm)

    with open(os.path.join(ROOT, "g2_fragment_example.json")) as f:
        frame = next(c for c in json.load(f)["components"] if c["name"] == "head")["frame"]
    t = frame["translation"]
    assert [rel[0][3] * 1000, rel[1][3] * 1000, rel[2][3] * 1000] == pytest.approx([t["x"], t["y"], t["z"]], abs=0.01)
    ov = frame["orientation"]["value"]
    assert quat_to_ov(matrix_to_quat(rel)) == pytest.approx((ov["x"], ov["y"], ov["z"], ov["th"]), abs=1e-6)


def _urdf_mount(path, joint):
    """``(parent link, xyz in meters, rotation matrix)`` of a fixed joint in a URDF."""
    j = next(j for j in ET.parse(path).getroot().findall("joint") if j.get("name") == joint)
    o = j.find("origin")
    xyz = [float(v) for v in o.get("xyz").split()]
    r, p, y = (float(v) for v in o.get("rpy").split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rot = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    return j.find("parent").get("link"), xyz, rot


@pytest.mark.parametrize(
    "component, joint, parent, chain",
    [
        ("lidar", "lidar_chest_front_joint", "waist", "x2_ultra_n_waist.urdf"),
        ("camera-head-color", "rgbd_head_front_joint", "head", "x2_ultra_n_head.urdf"),
        ("camera-head-depth", "rgbd_head_front_joint", "head", "x2_ultra_n_head.urdf"),
        # The torso topic's IMU: on an X2 Ultra -N standing still, its gravity placed on torso_link
        # matched the floor the lidar saw (4.6 against 4.5 degrees of lean; 3.3 on the pelvis).
        ("imu", "imu_in_torso_joint", "waist", "x2_ultra_n_waist.urdf"),
    ],
)
def test_x2_fragment_sensor_frames_match_urdf(component, joint, parent, chain):
    # The example is for an X2 Ultra -N, AgiBot's description v1.4.0. A sensor hangs from the
    # component whose chain ends at the link the description mounts it on, so it moves with it.
    src = os.path.join(ROOT, "third_party", "agibot_x2_urdf", "v1.4.0", "X2-Ultra.urdf")
    link, xyz, rot = _urdf_mount(src, joint)
    links = ET.parse(os.path.join(ROOT, "src", "agibot_x2", "urdf", chain)).getroot().findall("link")
    assert links[-1].get("name") == link

    with open(os.path.join(ROOT, "x2_fragment_example.json")) as f:
        frame = next(c for c in json.load(f)["components"] if c["name"] == component)["frame"]
    assert frame["parent"] == parent
    t = frame["translation"]
    assert [v * 1000 for v in xyz] == pytest.approx([t["x"], t["y"], t["z"]], abs=0.01)
    no_turn = {"value": {"x": 0, "y": 0, "z": 1, "th": 0}}
    ov = frame.get("orientation", no_turn)["value"]
    assert quat_to_ov(matrix_to_quat(rot)) == pytest.approx((ov["x"], ov["y"], ov["z"], ov["th"]), abs=1e-6)


@pytest.mark.parametrize(
    "description, joint",
    [("v1.3.0/x2_ultra.urdf", "lidar_chest_front"), ("v1.4.0/X2-Ultra.urdf", "lidar_chest_front_joint")],
)
def test_x2_lidar_images_turn_by_the_description_mount(description, joint):
    # Every X2 has the lidar on its side, the same way: the images turn its points by this.
    _, _, rot = _urdf_mount(os.path.join(ROOT, "third_party", "agibot_x2_urdf", description), joint)
    assert np.allclose(x2_lidar.TO_TORSO, rot, atol=1e-9)


def test_x2_fragment_leg_odometry_sits_at_the_pelvis():
    # Its velocity is in base_link's axes: the pelvis, where the waist and legs start.
    with open(os.path.join(ROOT, "x2_fragment_example.json")) as f:
        comps = {c["name"]: c for c in json.load(f)["components"]}
    assert comps["leg-odometry"]["model"] == "viam:agibot:x2-leg-odometry"
    assert comps["leg-odometry"]["frame"] == comps["waist"]["frame"]


@pytest.mark.parametrize("urdf", ["g2_left_arm.urdf", "g2_right_arm.urdf"])
def test_wrist_limits_fit_inside_the_gdk_coupled_bound(urdf):
    # Viam's planner only knows per-joint limits, so every corner of the joint 6/7 box (plus the
    # slack a target may be clamped from) must pass the GDK's coupled wrist check.
    chain = Chain.load(urdf)
    j6, j7 = chain.movable[5], chain.movable[6]
    for q6 in (j6.lower, j6.upper):
        for q7 in (j7.lower, j7.upper):
            for a6, a7, b in arm._WRIST_BOUNDS:
                assert a6 * q6 + a7 * q7 <= b, (urdf, q6, q7)


async def test_arm_refuses_a_target_that_breaks_a_coupled_limit(fake):
    # The wrist pose the planner picked for chess on G2-Genie, which the GDK refused.
    a = make(arm.G2RightArm)
    with pytest.raises(ValueError, match="coupled joint limit"):
        a._check_coupled([0, 0, 0, 0, 0, 0.774942205874334, 1.0841493221382])
    b = make(arm.G2Body)
    with pytest.raises(ValueError, match="coupled joint limit"):
        await b.move_to_joint_positions(JointPositions(values=[0, 0, 20, -24, 0]))
    assert fake.joint_requests == []
