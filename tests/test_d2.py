import asyncio
import io
import json
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from fake_ros import Bag
from PIL import Image
from viam.components.arm import KinematicsFileFormat
from viam.components.base import Vector3
from viam.media.video import CameraMimeType
from viam.proto.app.robot import ComponentConfig
from viam.utils import dict_to_struct

from agibot_d2 import aimdk, base, camera, d2, kinematics, leg, lidar, movement_sensor, odometry, power_sensor
from agibot_g2.kinematics import matrix_to_quat, quat_to_ov

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# The robot's base_link has +X forward and +Y left; a Viam base has +Y forward and +X right.
TO_VIAM_BASE = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def make(cls, **attrs):
    c = ComponentConfig(name="x", attributes=dict_to_struct(attrs))
    cls.validate_config(c)
    return cls.new(c, {})


async def published(world, count=1):
    for _ in range(100):
        msgs = world.published_on(base.TOPIC)
        if len(msgs) >= count:
            return msgs
        await asyncio.sleep(0.01)
    raise AssertionError("no velocity was published")


# --- robot state ---


def test_state_is_parsed_once_for_each_message():
    msg = Bag(data=json.dumps({"mc_robot_status": {"mode": "sit"}}))
    first = aimdk.parse_state(msg)
    assert first["mc_robot_status"]["mode"] == "sit"
    assert aimdk.parse_state(Bag(data=msg.data)) is first
    with pytest.raises(RuntimeError, match="not JSON"):
        aimdk.parse_state(Bag(data="{"))


def test_scrub_drops_what_should_not_leave_the_robot():
    state = {
        "device_info": {"sn": "D2MAX0001", "software_version": "v1", "wifi_mac": "aa:bb"},
        "wifi_state": {"ssid": "lab", "password": "hunter2"},
        "modems": [{"imei": "1", "signal": 3}],
    }
    assert aimdk.scrub(state) == {"device_info": {"software_version": "v1"}, "wifi_state": {"ssid": "lab"}, "modems": [{"signal": 3}]}


async def test_mode_comes_from_the_service_when_there_is_no_snapshot(d2ros):
    d2ros.messages.clear()
    d2ros.mode = "sit"
    assert await aimdk.current_mode() == "sit"
    assert d2ros.attempts[aimdk.SRV_GET_ACTION[0]] == 3


# --- base ---


async def test_base_needs_a_walking_mode(d2ros):
    b = make(base.D2Base)
    with pytest.raises(RuntimeError, match="flat_locomotion"):
        await b.set_velocity(Vector3(x=0, y=300, z=0), Vector3(x=0, y=0, z=0))
    assert not d2ros.published_on(base.TOPIC)
    assert not await b.is_moving()


@pytest.mark.parametrize("mode", ["flat_locomotion", "stair_locomotion", "locomotion"])
async def test_base_velocity(d2ros, mode):
    d2ros.set_mode(mode)
    b = make(base.D2Base)
    await b.set_velocity(Vector3(x=-200, y=300, z=0), Vector3(x=0, y=0, z=30))
    assert await b.is_moving()
    msg = (await published(d2ros))[-1]
    assert (msg.forward_velocity, msg.lateral_velocity) == pytest.approx((0.3, 0.2))
    assert msg.angular_velocity == pytest.approx(math.radians(30))
    assert msg.source == "sdk_viam" and msg.header.stamp.sec > 0
    await b.stop()
    assert not await b.is_moving()
    await asyncio.sleep(0.4)
    assert d2ros.published_on(base.TOPIC)[-1].forward_velocity == 0.0


async def test_base_keeps_to_its_speed_limits(d2ros):
    d2ros.set_mode("flat_locomotion")
    b = make(base.D2Base)
    await b.set_velocity(Vector3(x=0, y=5000, z=0), Vector3(x=0, y=0, z=-900))
    msg = (await published(d2ros))[-1]
    assert msg.forward_velocity == pytest.approx(base.MAX_FORWARD_M_PER_SEC)
    assert msg.angular_velocity == pytest.approx(-base.MAX_ANGULAR_RAD_PER_SEC)
    b = make(base.D2Base, max_forward_m_per_sec=0.25, width_m=0.4)
    await b.set_power(Vector3(x=0, y=1.0, z=0), Vector3(x=0, y=0, z=0))
    await asyncio.sleep(0.1)
    assert d2ros.published_on(base.TOPIC)[-1].forward_velocity == pytest.approx(0.25)
    assert (await b.get_properties()).width_meters == pytest.approx(0.4)
    with pytest.raises(ValueError, match="max_forward_m_per_sec"):
        make(base.D2Base, max_forward_m_per_sec=0)


async def test_base_auto_mode_waits_for_the_switch_to_finish(d2ros):
    d2ros.switching = 2
    b = make(base.D2Base, auto_mode=True)
    await b.move_straight(100, 500)  # 0.2 s at 0.5 m/s
    assert d2ros.mode == "flat_locomotion" and d2ros.switching == 0
    await asyncio.sleep(0.1)
    forward = [m.forward_velocity for m in d2ros.published_on(base.TOPIC)]
    assert 0.5 in forward and forward[-1] == 0.0


async def test_base_does_not_walk_with_the_emergency_stop_pressed(d2ros):
    d2ros.set_mode("flat_locomotion")
    d2ros.estop = "EMERGENCY_STOP_STATE_PHYSICAL"
    d2ros.refresh()
    b = make(base.D2Base)
    with pytest.raises(RuntimeError, match="emergency stop"):
        await b.spin(90, 45)
    assert not d2ros.published_on(base.TOPIC)
    await b.stop()  # stopping is always allowed


async def test_closing_the_base_sends_zero_velocities(d2ros):
    d2ros.set_mode("flat_locomotion")
    b = make(base.D2Base)
    await b.set_power(Vector3(x=0, y=0.5, z=0), Vector3(x=0, y=0, z=0))
    await published(d2ros)
    await b.close()
    assert d2ros.published_on(base.TOPIC)[-1].forward_velocity == 0.0


# --- whole robot ---


async def test_status(d2ros):
    robot = make(d2.D2)
    st = await robot.do_command({"command": "status"})
    assert st["mode"] == "stand" and st["emergency_stop"] == aimdk.ESTOP_NONE
    assert st["battery_percent"] == 72 and st["hottest_joint_c"] == 47
    assert st["sensor_rates_hz"]["COMPONENT_LIDAR_1"] == {"actual": 9.9, "expected": 10.0}
    assert st["wifi"] == {"network_ok": True, "ssid": "lab", "signal_level_dbm": -51}
    assert st["walking"] is False
    assert await robot.do_command({"command": "get_mode"}) == {"mode": "stand", "mode_status": "running"}


async def test_state_command_has_no_secrets(d2ros):
    state = (await make(d2.D2).do_command({"command": "state"}))["state"]
    text = json.dumps(state)
    assert "hunter2" not in text and "D2MAX0001" not in text and "aa:bb" not in text
    assert state["wifi_state"]["ssid"] == "lab" and state["mc_robot_status"]["mode"] == "stand"


async def test_set_mode(d2ros):
    robot = make(d2.D2)
    assert await robot.do_command({"command": "set_mode", "mode": "sit"}) == {"mode": "sit"}
    assert d2ros.mode == "sit"
    request = d2ros.calls[-1][1]
    assert request.source == "sdk_viam" and request.command.action_desc == "sit"
    assert d2ros.attempts[aimdk.SRV_SET_ACTION[0]] == 1  # a mode switch is never sent twice
    await robot.do_command({"command": "set_mode", "mode": "crouch"})  # a name from earlier firmware
    with pytest.raises(ValueError, match="flat_locomotion"):
        await robot.do_command({"command": "set_mode", "mode": "FLY"})
    d2ros.refusal = (100, "legs are not powered")
    with pytest.raises(RuntimeError, match="not ready.*legs are not powered"):
        await robot.do_command({"command": "set_mode", "mode": "stand"})


async def test_set_mode_without_an_answer_says_the_result_is_unknown(d2ros):
    def silent(req):
        raise TimeoutError("no answer from the service after 1 tries")

    d2ros.serve(aimdk.SRV_SET_ACTION, silent)
    with pytest.raises(TimeoutError, match="read its mode before asking again"):
        await make(d2.D2).do_command({"command": "set_mode", "mode": "stand"})


async def test_leaving_a_gait_stops_the_velocity_stream(d2ros):
    d2ros.set_mode("flat_locomotion")
    b = make(base.D2Base)
    await b.set_power(Vector3(x=0, y=0.5, z=0), Vector3(x=0, y=0, z=0))
    await make(d2.D2).do_command({"command": "set_mode", "mode": "sit"})
    assert not await b.is_moving()


async def test_dock(d2ros):
    robot = make(d2.D2)
    assert await robot.do_command({"command": "dock"}) == {"accepted": True, "message": "docking started"}
    assert d2ros.attempts[aimdk.SRV_DOCKING[0]] == 1 and d2ros.docking_requests == 1


async def test_dock_finds_the_service_under_another_name(d2ros):
    handler = d2ros.services.pop(aimdk.SRV_DOCKING[0])
    d2ros.service_types.pop(aimdk.SRV_DOCKING[0])
    d2ros.serve(aimdk.SRV_DOCKING, handler, name="/docking_5Fcommand")
    assert (await make(d2.D2).do_command({"command": "dock"}))["accepted"] is True
    assert d2ros.calls[-1][0] == "/docking_5Fcommand"


async def test_lights(d2ros):
    robot = make(d2.D2)
    out = await robot.do_command({"command": "set_light", "light": "illumination_1", "brightness_percent": 40})
    assert out["brightness_percent"] == 40 and d2ros.lights[43]["frequency_hz"] == 10000
    await robot.do_command({"command": "set_light", "light": "rgb_2", "red": 255, "blue": 10})
    assert d2ros.lights[46] == {"brightness_percent": 0, "frequency_hz": 10000, "red": 255, "green": 0, "blue": 10}
    lights = (await robot.do_command({"command": "get_lights"}))["lights"]
    assert [light["light"] for light in lights] == list(aimdk.LIGHTS)
    with pytest.raises(ValueError, match="light must be one of"):
        await robot.do_command({"command": "set_light", "light": "disco", "red": 1})
    with pytest.raises(ValueError, match="brightness_percent"):
        await robot.do_command({"command": "set_light", "light": "illumination_2", "red": 1})
    with pytest.raises(ValueError, match="0 to 255"):
        await robot.do_command({"command": "set_light", "light": "rgb_1", "red": 300})


async def test_joint_states(d2ros):
    joints = [
        Bag(name=n, position=0.1 * i, velocity=0.0, effort=1.5, coil_temp=40.0, motor_temp=45.0, motor_vol=57.5)
        for i, n in enumerate(aimdk.JOINTS)
    ]
    d2ros.messages[aimdk.JOINT_STATE_TOPIC] = Bag(joints=joints)
    states = await make(d2.D2).do_command({"command": "joint_states"})
    assert list(states) == aimdk.JOINTS and len(states) == 16
    assert states["rr_foot_joint"] == {
        "position": pytest.approx(1.5),
        "velocity": 0.0,
        "effort": 1.5,
        "coil_temperature_c": 40.0,
        "motor_temperature_c": 45.0,
        "motor_volts": 57.5,
    }


async def test_ros_graph_and_unknown_command(d2ros):
    robot = make(d2.D2)
    out = await robot.do_command({"command": "ros_graph", "prefix": "/aimdk"})
    assert aimdk.SRV_SET_ACTION[0] in out["services"] and "environment" in out
    with pytest.raises(NotImplementedError, match="set_light"):
        await robot.do_command({"command": "dance"})


# --- IMU and odometry ---


async def test_movement_sensor(d2ros):
    d2ros.messages[movement_sensor.TOPIC] = Bag(
        orientation=Bag(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)),
        angular_velocity=Bag(x=0.0, y=0.0, z=1.0),
        linear_acceleration=Bag(x=0.0, y=0.0, z=9.8),
    )
    s = make(movement_sensor.D2MovementSensor)
    o = await s.get_orientation()
    assert o.o_z == pytest.approx(1.0) and o.theta == pytest.approx(90.0)
    assert (await s.get_angular_velocity()).z == pytest.approx(math.degrees(1.0))
    assert (await s.get_linear_acceleration()).z == pytest.approx(9.8)
    props = await s.get_properties()
    assert props.orientation_supported and not props.linear_velocity_supported
    with pytest.raises(NotImplementedError):
        await s.get_linear_velocity()


async def test_odometry(d2ros):
    d2ros.messages[odometry.TOPIC] = Bag(
        header=Bag(frame_id="odom"),
        child_frame_id="base_link",
        pose=Bag(pose=Bag(position=Bag(x=1.0, y=2.0, z=0.3), orientation=Bag(x=0.0, y=0.0, z=1.0, w=0.0))),
        twist=Bag(twist=Bag(linear=Bag(x=0.4, y=-0.1, z=0.0), angular=Bag(x=0.0, y=0.0, z=0.5))),
    )
    s = make(odometry.D2Odometry)
    # the robot sends the velocity in odom; facing backward there, (0.4, -0.1) is 0.4 backward and 0.1 left,
    # and Viam has y forward and x right
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == pytest.approx((-0.1, -0.4, 0.0))
    assert (await s.get_angular_velocity()).z == pytest.approx(math.degrees(0.5))
    assert abs((await s.get_orientation()).theta) == pytest.approx(180.0)
    assert set(await s.get_readings()) == {"linear_velocity", "angular_velocity", "orientation"}
    raw = (await s.do_command({"command": "odometry"}))["odometry"]
    pose = raw["pose"]["pose"]["position"]
    assert (pose["x"], pose["y"], pose["z"]) == (1.0, 2.0, 0.3)
    # the raw message is passed on as sent
    assert (raw["twist"]["twist"]["linear"]["x"], raw["twist"]["twist"]["linear"]["y"]) == (0.4, -0.1)


def _odometry_at(yaw_deg, linear, pitch_deg=0.0, orientation=None):
    """A message from a robot turned ``yaw_deg`` in odom, then pitched nose-down by ``pitch_deg``."""
    hy, hp = math.radians(yaw_deg) / 2, math.radians(pitch_deg) / 2
    # a turn about Z, then one about the turned Y
    q = Bag(w=math.cos(hy) * math.cos(hp), x=-math.sin(hy) * math.sin(hp), y=math.cos(hy) * math.sin(hp), z=math.sin(hy) * math.cos(hp))
    return Bag(
        header=Bag(frame_id="odom"),
        child_frame_id="base_link",
        pose=Bag(pose=Bag(position=Bag(x=0.0, y=0.0, z=0.5), orientation=orientation or q)),
        twist=Bag(twist=Bag(linear=Bag(x=linear[0], y=linear[1], z=linear[2]), angular=Bag(x=0.0, y=0.0, z=0.0))),
    )


async def test_odometry_velocity_is_forward_on_y_whichever_way_the_robot_faces(d2ros):
    s = make(odometry.D2Odometry)
    # what a D2 Max sent while driving forward at 0.72 m/s, facing 79.6 degrees left of where odom began
    d2ros.messages[odometry.TOPIC] = _odometry_at(79.6, (0.13, 0.72, 0.0))
    v = await s.get_linear_velocity()
    assert (v.x, v.y) == pytest.approx((0.0, 0.73), abs=0.01)
    # and while backing up at 0.94 m/s, facing 83.6 degrees right
    d2ros.messages[odometry.TOPIC] = _odometry_at(-83.6, (-0.10, 0.94, 0.0))
    v = (await s.get_readings())["linear_velocity"]
    assert (v.x, v.y) == pytest.approx((0.0, -0.94), abs=0.01)
    # facing the way odom began: 0.5 forward and 0.2 to the left
    d2ros.messages[odometry.TOPIC] = _odometry_at(0.0, (0.5, 0.2, 0.0))
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == pytest.approx((-0.2, 0.5, 0.0))
    # a step to the left is negative x at any heading, as a base's set_velocity has it
    d2ros.messages[odometry.TOPIC] = _odometry_at(90.0, (-0.3, 0.0, 0.0))
    v = await s.get_linear_velocity()
    assert (v.x, v.y) == pytest.approx((-0.3, 0.0), abs=1e-9)
    # pitched nose-down 10 degrees and moving level: mostly forward, and a little up in the body's axes
    d2ros.messages[odometry.TOPIC] = _odometry_at(90.0, (0.0, 1.0, 0.0), pitch_deg=10.0)
    v = await s.get_linear_velocity()
    assert (v.x, v.y, v.z) == pytest.approx((0.0, math.cos(math.radians(10)), math.sin(math.radians(10))), abs=1e-9)


async def test_odometry_velocity_is_on_the_axes_the_base_is_driven_on(d2ros):
    """What the base is told (mm/s) is what the odometry reads back (m/s), sideways included."""
    d2ros.set_mode("flat_locomotion")
    b = make(base.D2Base)
    await b.set_velocity(Vector3(x=200, y=300, z=0), Vector3(x=0, y=0, z=0))
    sent = (await published(d2ros))[-1]
    await b.stop()
    # a robot doing just that while facing 120 degrees in odom, where it reports its velocity
    yaw = math.radians(120.0)
    forward, left = sent.forward_velocity, sent.lateral_velocity
    in_odom = (forward * math.cos(yaw) - left * math.sin(yaw), forward * math.sin(yaw) + left * math.cos(yaw), 0.0)
    d2ros.messages[odometry.TOPIC] = _odometry_at(120.0, in_odom)
    v = await make(odometry.D2Odometry).get_linear_velocity()
    assert (v.x, v.y) == pytest.approx((0.2, 0.3), abs=1e-9)


# --- lidar and cameras ---


def _cloud(points, extra="intensity"):
    fields = [Bag(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(["x", "y", "z", extra])]
    data = b"".join(struct.pack("<4f", *p) for p in points)
    return Bag(
        fields=fields,
        point_step=16,
        width=len(points),
        height=1,
        row_step=16 * len(points),
        data=data,
        is_bigendian=False,
        header=Bag(frame_id="rslidar_front"),
    )


async def test_lidar(d2ros):
    d2ros.messages[lidar.topic("front")] = _cloud([(1.0, 2.0, 3.0, 9.0), (float("nan"), 0, 0, 0)])
    front = make(lidar.D2Lidar)
    pcd, mime = await front.get_point_cloud()
    assert mime == CameraMimeType.PCD and b"POINTS 1" in pcd and b"FIELDS x y z intensity" in pcd
    assert (await front.do_command({"command": "info"}))["frame_id"] == "rslidar_front"
    # a caller that maps the floor plan asks for a height band, judged where it has the lidar mounted
    d2ros.messages[lidar.topic("front")] = _cloud([(1.0, 0.0, 0.0, 1.0), (1.0, 0.0, 3.0, 1.0), (1.0, 0.0, -0.5, 1.0)])
    band = {"crop": {"z_min": 0.15, "z_max": 1.8, "mount": {"z": 0.3}}}
    pcd, _ = await front.get_point_cloud(extra=band)
    assert b"POINTS 1" in pcd and struct.unpack("<3f", pcd[-16:-4]) == (1.0, 0.0, 0.0)
    assert b"POINTS 3" in (await front.get_point_cloud())[0]
    with pytest.raises(ValueError, match="z_min"):
        await front.get_point_cloud(extra={"crop": {"z_min": 2, "z_max": 1}})
    d2ros.messages[lidar.topic("front")] = _cloud([(1.0, 2.0, 3.0, 9.0), (float("nan"), 0, 0, 0)])
    images, _ = await front.get_images()
    assert [i.name for i in images] == ["front-top", "front-panorama"]
    # The images are drawn in the robot's axes (+X forward), which the calibrated mount in the
    # fragment agrees with once turned to the Viam base's (+Y forward).
    with open(os.path.join(ROOT, "d2_fragment_example.json")) as f:
        mount = next(c for c in json.load(f)["components"] if c["name"] == "lidar")["frame"]["orientation"]["value"]
    ov = quat_to_ov(matrix_to_quat((TO_VIAM_BASE @ lidar.TO_BODY["front"]).tolist()))
    assert ov[:3] == pytest.approx((mount["x"], mount["y"], mount["z"]), abs=0.02) and ov[3] == pytest.approx(mount["th"], abs=0.5)
    assert "rear" not in lidar.TO_BODY
    # the flagship's second lidar
    d2ros.messages[lidar.topic("rear")] = _cloud([(1.0, 0.0, 0.0, 1.0), (2.0, 0.0, 0.0, 1.0)])
    pcd, _ = await make(lidar.D2Lidar, lidar="rear").get_point_cloud()
    assert b"POINTS 2" in pcd
    with pytest.raises(ValueError, match="front"):
        make(lidar.D2Lidar, lidar="top")


def _nv12(width, height, y, u, v, step=None):
    step = step or width
    luma = np.full((height, step), y, dtype=np.uint8)
    chroma = np.zeros((height // 2, step), dtype=np.uint8)
    chroma[:, 0:width:2] = u
    chroma[:, 1:width:2] = v
    return Bag(
        encoding="nv12",
        width=width,
        height=height,
        step=step,
        data=luma.tobytes() + chroma.tobytes(),
        header=Bag(stamp=Bag(sec=100, nanosec=5)),
    )


def test_nv12_colors():
    # video-range BT.601: these are pure red, white and black
    assert camera.nv12_to_rgb(_nv12(4, 2, 81, 90, 240).data, 4, 2)[0, 0] == pytest.approx([255, 0, 0], abs=3)
    assert camera.nv12_to_rgb(_nv12(4, 2, 235, 128, 128).data, 4, 2)[1, 3] == pytest.approx([255, 255, 255], abs=1)
    assert camera.nv12_to_rgb(_nv12(4, 2, 16, 128, 128).data, 4, 2)[0, 0] == pytest.approx([0, 0, 0], abs=1)
    # rows padded past the image's width
    assert camera.nv12_to_rgb(_nv12(4, 2, 81, 90, 240, step=8).data, 4, 2, step=8).shape == (2, 4, 3)
    with pytest.raises(ValueError, match="needs 12 bytes"):
        camera.nv12_to_rgb(b"\0" * 5, 4, 2)


@pytest.mark.parametrize("downscale,size", [(1, (16, 8)), (2, (8, 4)), (4, (4, 2))])
async def test_front_camera(d2ros, downscale, size):
    d2ros.messages[camera.CAMERAS["front"].image] = _nv12(16, 8, 81, 90, 240)
    d2ros.messages[camera.CAMERAS["front"].info] = Bag(
        width=32, height=16, k=[100.0, 0.0, 16.0, 0.0, 100.0, 8.0, 0.0, 0.0, 1.0], d=[0.1, 0.2], distortion_model="rational_polynomial"
    )
    cam = make(camera.D2Camera, downscale=downscale)
    images, meta = await cam.get_images()
    assert images[0].name == "front" and images[0].mime_type == CameraMimeType.JPEG
    pil = Image.open(io.BytesIO(images[0].data))
    assert pil.size == size
    r, g, b = pil.convert("RGB").getpixel((1, 1))
    assert r > 200 and g < 60 and b < 60
    assert meta.captured_at.ToNanoseconds() == 100_000_000_005
    # the camera info is for an image twice the size of the one the camera sends
    props = await cam.get_properties()
    assert (props.intrinsic_parameters.width_px, props.intrinsic_parameters.height_px) == size
    assert props.intrinsic_parameters.focal_x_px == pytest.approx(50.0 / downscale)
    assert props.intrinsic_parameters.center_y_px == pytest.approx(4.0 / downscale)
    assert not props.supports_pcd
    # viam-server fails the call on a distortion model it does not know, and this is one
    assert not props.HasField("distortion_parameters")
    with pytest.raises(NotImplementedError, match="no point cloud"):
        await cam.get_point_cloud()


async def test_tof_camera(d2ros):
    source = camera.CAMERAS["tof_left"]
    depth = struct.pack("<4f", 0.5, 1.25, float("nan"), 3.0)
    d2ros.messages[source.image] = Bag(
        encoding="32FC1", width=2, height=2, step=8, data=depth, is_bigendian=False, header=Bag(stamp=Bag(sec=0, nanosec=0))
    )
    d2ros.messages[source.cloud] = _cloud([(0.5, 0.0, 0.1, 0.9)], extra="confidence")
    cam = make(camera.D2Camera, camera="tof_left")
    images, _ = await cam.get_images()
    assert images[0].mime_type == CameraMimeType.VIAM_RAW_DEPTH
    assert struct.unpack(">4H", images[0].data[-8:]) == (500, 1250, 0, 3000)
    pcd, mime = await cam.get_point_cloud()
    assert mime == CameraMimeType.PCD and b"POINTS 1" in pcd
    props = await cam.get_properties()
    assert props.supports_pcd and props.mime_types == [CameraMimeType.VIAM_RAW_DEPTH]
    assert not props.HasField("intrinsic_parameters")
    # depth images are not made smaller, whatever downscale says
    d2ros.messages[source.info] = Bag(
        width=2, height=2, k=[116.0, 0.0, 1.2, 0.0, 117.0, 0.8, 0.0, 0.0, 1.0], d=[0.1, 0.2, 0.3, 0.4, 0.5], distortion_model="plumb_bob"
    )
    props = await cam.get_properties()
    # ROS's plumb_bob is Viam's brown_conrady, with the radial terms first
    assert props.distortion_parameters.model == "brown_conrady"
    assert list(props.distortion_parameters.parameters) == pytest.approx([0.1, 0.2, 0.5, 0.3, 0.4])
    intrinsics = props.intrinsic_parameters
    assert (intrinsics.width_px, intrinsics.height_px) == (2, 2)
    assert (intrinsics.focal_x_px, intrinsics.focal_y_px) == (116.0, 117.0)
    assert (intrinsics.center_x_px, intrinsics.center_y_px) == pytest.approx((1.2, 0.8))
    assert await cam.get_images(filter_source_names=["front"]) == ([], meta_empty())
    with pytest.raises(ValueError, match="camera must be one of"):
        make(camera.D2Camera, camera="tof_front")
    with pytest.raises(ValueError, match="downscale"):
        make(camera.D2Camera, downscale=3)


def meta_empty():
    from viam.proto.common import ResponseMetadata

    return ResponseMetadata()


# --- power ---


async def test_power_sensor(d2ros):
    s = make(power_sensor.D2PowerSensor)
    assert await s.get_voltage() == (58.0, False)
    assert await s.get_current() == (5.0, False)  # the robot draws 5 A
    assert await s.get_power() == pytest.approx(290.0)
    assert await s.get_battery_percent() == (72.0, False)
    r = await s.get_readings()
    assert r["battery_temperature_c"] == 30.5 and r["charging"] is False
    assert r["packs"] == [{"name": "battery1", "in_place": True, "percent": 70.0, "volts": 57.9, "amps": -2.5, "temperature_c": 0.0}]
    assert "battery_pack_info" in (await s.do_command({"command": "raw"}))["pmu_state"]

    d2ros.charge_input = "CHARGE_INPUT_STATE_PILE_ONLY"
    d2ros.refresh()
    assert await s.get_battery_percent() == (72.0, True)


async def test_power_sensor_falls_back_to_the_first_pack_in_place(d2ros):
    d2ros.pmu = {
        "battery_pack_info": {"voltage_volts": 0, "remaining_capacity_percent": 0},
        "battery1": {"inplace": 0, "remaining_capacity_percent": 0, "voltage_millivolts": 0},
        "battery2": {
            "inplace": 1,
            "remaining_capacity_percent": 17,
            "voltage_millivolts": 55200,
            "current_milliamps": 3000,
            "temperature_tenths_celsius": 285,
        },
    }
    d2ros.refresh()
    s = make(power_sensor.D2PowerSensor)
    assert await s.get_voltage() == (55.2, False)
    assert await s.get_current() == (-3.0, False)  # charging
    assert await s.get_battery_percent() == (17.0, False)
    assert (await s.get_readings())["battery_temperature_c"] == 28.5

    d2ros.pmu = {}
    d2ros.refresh()
    with pytest.raises(RuntimeError, match="no battery"):
        await s.get_voltage()


def test_fragment_example():
    with open(os.path.join(ROOT, "d2_fragment_example.json")) as f:
        comps = {c["name"]: c for c in json.load(f)["components"]}
    models = {
        m.MODEL: m
        for m in (
            d2.D2,
            base.D2Base,
            camera.D2Camera,
            leg.D2Leg,
            lidar.D2Lidar,
            movement_sensor.D2MovementSensor,
            odometry.D2Odometry,
            power_sensor.D2PowerSensor,
        )
    }
    assert {c["model"] for c in comps.values()} == {str(m) for m in models}
    for c in comps.values():
        cls = next(m for name, m in models.items() if str(name) == c["model"])
        cls.validate_config(ComponentConfig(name=c["name"], attributes=dict_to_struct(c["attributes"])))
    assert {c["attributes"]["camera"] for c in comps.values() if c["model"].endswith("d2-camera")} == set(camera.CAMERAS)
    assert comps["base"]["frame"]["parent"] == "world"

    # An orientation vector is where the sensor looks. A camera looks along its z axis, with x to
    # the right of the image: th is -90 when the image is the right way up.
    def looks(name):
        frame = comps[name]["frame"]
        assert frame["parent"] == "base"
        v = frame["orientation"]["value"]
        return (v["x"], v["y"], v["z"]), v["th"]

    # A Viam base has +Y forward and +X to the right.
    forward, th = looks("camera-front")
    assert forward == pytest.approx((0, 1, 0), abs=0.01) and th == pytest.approx(-90, abs=1)
    # a camera in the robot's axes looking along +X, turned to the base's
    optical = TO_VIAM_BASE @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    assert quat_to_ov(matrix_to_quat(optical.tolist())) == pytest.approx((0, 1, 0, -90), abs=1e-6)
    assert looks("lidar")[0] == pytest.approx((0, 1, 0), abs=0.02)
    # the legs, the IMU and the odometry are in the robot's axes: +X forward, which is the base's +Y
    legs = {c["attributes"]["leg"]: name for name, c in comps.items() if c["model"].endswith("d2-leg")}
    assert set(legs) == set(kinematics.LEGS)
    for name in ("imu", "odometry", *legs.values()):
        assert comps[name]["frame"] == {
            "parent": "base",
            "orientation": {"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": 1, "th": 90}},
        }
    assert quat_to_ov(matrix_to_quat(TO_VIAM_BASE.tolist())) == pytest.approx((0, 0, 1, 90), abs=1e-6)
    box = comps["base"]["frame"]["geometry"]
    assert box["y"] > box["x"]  # longer than it is wide
    down = -math.sin(math.radians(30))
    for name, (x, y) in {"tof-left": (-1, 0), "tof-right": (1, 0), "tof-back": (0, -1)}.items():
        direction, th = looks(name)
        level = math.cos(math.radians(30))
        assert direction == pytest.approx((x * level, y * level, down), abs=0.03), name
        assert th == pytest.approx(-90, abs=1), name
        # each is on the side of the body it looks out from
        t = comps[name]["frame"]["translation"]
        assert t["x"] * x + t["y"] * y > 100, name
    assert comps["camera-front"]["frame"]["translation"]["y"] > comps["lidar"]["frame"]["translation"]["y"] > 300


# What a D2 Max reports sitting: hip, thigh and knee in radians.
SITTING = {
    "front_left": (0.528, 1.2276, -2.7706),
    "front_right": (-0.528, 1.2438, -2.7766),
    "rear_left": (0.5251, -1.2432, 2.7706),
    "rear_right": (-0.5303, -1.2413, 2.7739),
}


def _joint(name, position):
    return Bag(name=name, position=position, velocity=0.0, effort=0.0, coil_temp=30.0, motor_temp=33.0, motor_vol=59.0)


def _sitting(d2ros):
    positions = {}
    for name, angles in SITTING.items():
        positions.update(zip(kinematics.joint_names(name), angles))
        positions[kinematics.wheel_joint(name)] = 12.5  # the wheels have turned a couple of times
    d2ros.messages[aimdk.JOINT_STATE_TOPIC] = Bag(joints=[_joint(n, positions[n]) for n in aimdk.JOINTS])


async def test_leg_reports_and_refuses(d2ros):
    _sitting(d2ros)
    fl = make(leg.D2Leg, leg="front_left")
    assert fl.joint_names == ["fl_hip_joint", "fl_thigh_joint", "fl_knee_joint"]
    assert (await fl.get_joint_positions()).values == pytest.approx([math.degrees(a) for a in SITTING["front_left"]])
    states = await fl.do_command({"command": "joint_states"})
    assert list(states) == [*fl.joint_names, "fl_foot_joint"] and states["fl_foot_joint"]["position"] == 12.5
    assert await fl.do_command({"command": "joint_names"}) == {"joint_names": fl.joint_names, "wheel": "fl_foot_joint"}
    assert not await fl.is_moving() and not await fl.get_manual_mode()
    await fl.stop()
    for move in (fl.move_to_joint_positions, fl.move_through_joint_positions, fl.move_to_position, fl.set_manual_mode):
        with pytest.raises(PermissionError, match="only reports"):
            await move(None)
    assert d2ros.published == []
    with pytest.raises(ValueError, match="leg must be one of"):
        make(leg.D2Leg)
    with pytest.raises(ValueError, match="leg must be one of"):
        make(leg.D2Leg, leg="fl")
    del d2ros.messages[aimdk.JOINT_STATE_TOPIC].joints[0]
    with pytest.raises(RuntimeError, match="did not report joints"):
        await fl.get_joint_positions()


async def test_leg_kinematics(d2ros):
    _sitting(d2ros)
    ends = {}
    for name, prefix in kinematics.LEGS.items():
        one = make(leg.D2Leg, leg=name)
        fmt, urdf = await one.get_kinematics()
        assert fmt == KinematicsFileFormat.KINEMATICS_FILE_FORMAT_URDF
        root = ET.fromstring(urdf)
        joints = root.findall("joint")
        # the wheel is fixed to the calf, so the chain has three joints and four drawn links
        assert [j.get("name") for j in joints if j.get("type") == "revolute"] == one.joint_names
        assert [j.get("name") for j in joints if j.get("type") == "fixed"] == [f"{prefix}_foot_joint"]
        assert len(root.findall("link/collision/geometry/box")) == 4 and root.find("link").get("name") == "base_link"
        # the frame system refuses a joint outside its limits, and a sitting robot is past the robot's own
        for joint, angle in zip(joints, SITTING[name]):
            assert float(joint.find("limit").get("lower")) < angle < float(joint.find("limit").get("upper"))
        # straight down, the wheel's axle is under the thigh's, the two links' lengths below the body
        fore, left = (1 if prefix[0] == "f" else -1), (1 if prefix[1] == "l" else -1)
        down = one.chain.forward((0, 0, 0))
        assert (down[0][3], down[1][3], down[2][3]) == pytest.approx((fore * 0.3405, left * 0.2165, -0.565), abs=1e-4)
        ends[name] = await one.get_end_position()
    # sitting, the legs are folded and splayed: the wheels rest beside the body, the same for all four
    for name, prefix in kinematics.LEGS.items():
        fore, left = (1 if prefix[0] == "f" else -1), (1 if prefix[1] == "l" else -1)
        end = ends[name]
        assert (end.x * fore, end.y * left, end.z) == pytest.approx((371, 249, -18), abs=3), name
