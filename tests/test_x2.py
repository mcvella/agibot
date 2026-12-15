import asyncio
import io
import itertools
import math
import os
import struct
import xml.etree.ElementTree as ET

import fake_ros
import numpy as np
import pytest
from fake_ros import Bag
from PIL import Image
from viam.components.arm import JointPositions
from viam.components.base import Vector3
from viam.media.video import CameraMimeType
from viam.proto.app.robot import ComponentConfig
from viam.utils import dict_to_struct

from agibot_g2.kinematics import Chain, _axis_angle, _identity, _mul, _origin, _vec
from agibot_x2 import aimdk, arm, base, camera, gripper, lidar, movement_sensor, odometry, voice, x2
from agibot_x2.kinematics import chain_path

FAST = {"speed_degs_per_sec": 3000, "move_timeout_sec": 5}


def make(cls, **attrs):
    c = ComponentConfig(name="x", attributes=dict_to_struct(attrs))
    cls.validate_config(c)
    return cls.new(c, {})


# --- kinematics ---


@pytest.mark.parametrize("variant", ["ultra", "ultra_n", "edu"])
@pytest.mark.parametrize(
    "part,group,count",
    [("left_arm", "arm", 7), ("right_arm", "arm", 7), ("waist", "waist", 3), ("left_leg", "leg", 6), ("right_leg", "leg", 6)],
)
def test_chains(variant, part, group, count):
    chain = Chain.load(chain_path(variant, part))
    assert len(chain.joint_names) == count
    assert all(aimdk.JOINT_GROUP[n] == group for n in chain.joint_names)


def test_head_chains():
    assert Chain.load(chain_path("ultra", "head")).joint_names == ["head_yaw_joint"]
    assert Chain.load(chain_path("ultra_n", "head")).joint_names == ["head_yaw_joint", "head_pitch_joint"]
    with pytest.raises(ValueError):
        chain_path("edu", "head")
    with pytest.raises(ValueError):
        make(arm.X2Head, variant="edu")


def test_arm_forward_kinematics_at_zero():
    left = Chain.load(chain_path("ultra_n", "left_arm")).forward([0.0] * 7)
    right = Chain.load(chain_path("ultra_n", "right_arm")).forward([0.0] * 7)
    # Arms hang down at the sides: wrist ~0.17 m outboard, below the shoulder.
    assert left[1][3] > 0.1 and right[1][3] < -0.1
    assert left[2][3] < 0.1 and abs(left[2][3] - right[2][3]) < 0.01


X2_SOURCES = {"ultra": "v1.3.0/x2_ultra.urdf", "ultra_n": "v1.4.0/X2-Ultra.urdf"}


def _posed_boxes(path, positions):
    """Corners of a chain's collision boxes by link, and each link's pose, in the root frame (radians)."""
    root = ET.parse(path).getroot()
    poses = {root.find("link").get("name"): _identity()}
    values = iter(positions)
    for j in root.findall("joint"):
        o = j.find("origin")
        m = _mul(poses[j.find("parent").get("link")], _origin(_vec(o.get("xyz")), _vec(o.get("rpy"))))
        if j.get("type") == "revolute":
            m = _mul(m, _axis_angle(_vec(j.find("axis").get("xyz")), next(values)))
        poses[j.find("child").get("link")] = m
    boxes = {}
    for link in root.findall("link"):
        c = link.find("collision")
        if c is None:
            continue
        o = c.find("origin")
        m = _mul(poses[link.get("name")], _origin(_vec(o.get("xyz")), _vec(o.get("rpy"))))
        half = [float(v) / 2 for v in c.find("geometry/box").get("size").split()]
        boxes[link.get("name")] = [
            [sum(m[r][k] * p[k] for k in range(3)) + m[r][3] for r in range(3)] for p in itertools.product(*[(-h, h) for h in half])
        ]
    return boxes, poses


@pytest.mark.parametrize("variant", ["ultra", "ultra_n"])
def test_chains_draw_each_link_once(variant):
    boxed = {}
    for part in ("left_arm", "right_arm", "waist", "head", "left_leg", "right_leg"):
        links = ET.parse(chain_path(variant, part)).getroot().findall("link")
        assert all(len(link.findall("collision")) <= 1 for link in links), part
        boxed[part] = [link.get("name") for link in links if link.find("collision") is not None]
    # The trunk is the waist's: the arms and head start at torso_link, the legs at the pelvis.
    assert boxed["waist"] == ["pelvis", "waist_yaw_link", "waist_pitch_link", "torso_link"]
    for part in ("left_arm", "right_arm", "head"):
        assert len(boxed[part]) >= 2 and "torso_link" not in boxed[part], part
    assert boxed["left_leg"] == boxed["right_leg"] == []


@pytest.mark.parametrize("variant", ["ultra", "ultra_n"])
@pytest.mark.parametrize("yaw, pitch", [(0, 0), (0, 5), (0, -5), (4, 0), (-4, 0)])
def test_chest_box_stops_just_behind_the_lidar(variant, yaw, pitch):
    # The chest lidar is flush with the shell. Something that holds a sensor can't block it, and
    # viam-labs:nav-stack's robot_body draws the waist as one footprint, the box around its boxes
    # seen from above: holding the lidar, it would lose the shadow the chest casts behind it. So
    # the footprint stops just short of the lidar, and stays short while the waist leans or twists.
    src = ET.parse(os.path.join(os.path.dirname(__file__), "..", "third_party", "agibot_x2_urdf", X2_SOURCES[variant]))
    joint = next(j for j in src.getroot().findall("joint") if j.find("child").get("link").startswith("lidar_chest_front"))
    assert joint.find("parent").get("link") == "torso_link"
    boxes, poses = _posed_boxes(chain_path(variant, "waist"), [math.radians(yaw), math.radians(pitch), 0.0])
    torso, mount = poses["torso_link"], _vec(joint.find("origin").get("xyz"))
    lx, ly, lz = (sum(torso[r][k] * mount[k] for k in range(3)) + torso[r][3] for r in range(3))
    xs, ys, zs = zip(*itertools.chain(*boxes.values()))
    assert min(zs) < lz < max(zs)
    assert not (min(xs) <= lx <= max(xs) and min(ys) <= ly <= max(ys))
    if yaw == pitch == 0:
        assert lx - max(xs) < 0.015 and max(ys) > 0.1 > -0.1 > min(ys)


# --- joint states ---


def test_parse_joint_states_by_name_and_by_index():
    names = aimdk.GROUP_JOINTS["waist"]
    by_name = fake_ros.joint_state_array(list(reversed(names)), [3.0, 2.0, 1.0])
    assert aimdk.parse_joint_states("waist", by_name)["waist_yaw_joint"]["position"] == 1.0
    unnamed = fake_ros.joint_state_array(["a", "b", "c"], [3.0, 2.0, 1.0])
    assert aimdk.parse_joint_states("waist", unnamed)["waist_yaw_joint"]["position"] == 3.0
    short = fake_ros.joint_state_array(["waist_yaw", "waist_pitch", "waist_roll"], [1.0, 2.0, 3.0])
    assert aimdk.parse_joint_states("waist", short)["waist_roll_joint"]["position"] == 3.0


async def test_get_joint_positions(x2ros):
    x2ros.set_joints(left_elbow_joint=-1.0, waist_pitch_joint=0.1)
    left = make(arm.X2LeftArm)
    assert (await left.get_joint_positions()).values[3] == pytest.approx(-57.2958, abs=1e-3)
    waist = make(arm.X2Waist)
    assert (await waist.get_joint_positions()).values[1] == pytest.approx(math.degrees(0.1))
    pose = await left.get_end_position()
    assert pose.y > 100


# --- arms and head ---


async def test_arm_needs_mode(x2ros):
    left = make(arm.X2LeftArm, **FAST)
    with pytest.raises(RuntimeError, match="UPPERBODY_REMOTE_SPLIT"):
        await left.move_to_joint_positions(JointPositions(values=[0, 10, 0, -30, 0, 0, 0]))
    assert not x2ros.published_on(aimdk.UPPER_BODY_TOPIC)


async def test_arm_move(x2ros):
    x2ros.set_mode(aimdk.ARM_MODE)
    x2ros.set_joints(right_elbow_joint=-0.5)
    left = make(arm.X2LeftArm, **FAST)
    await left.move_to_joint_positions(JointPositions(values=[0, 10, 0, -30, 0, 0, 0]))
    msgs = x2ros.published_on(aimdk.UPPER_BODY_TOPIC)
    assert msgs
    last = msgs[-1]
    assert last.arm_pos[1] == pytest.approx(math.radians(10))
    assert last.arm_pos[3] == pytest.approx(math.radians(-30))
    assert last.arm_pos[7 + 3] == pytest.approx(-0.5)  # right arm held where it was
    assert last.hand_sub_mode == 0 and last.source == aimdk.input_source_name()
    assert aimdk.input_source_name() in x2ros.registered_sources
    # The setpoint ramps instead of jumping.
    assert abs(msgs[0].arm_pos[3]) < math.radians(30)
    pos = (await left.get_joint_positions()).values
    assert pos[3] == pytest.approx(-30, abs=0.5)


async def test_arm_limits_and_auto_mode(x2ros):
    left = make(arm.X2LeftArm, auto_mode=True, **FAST)
    with pytest.raises(ValueError, match="outside"):
        await left.move_to_joint_positions(JointPositions(values=[0, 0, 0, 30, 0, 0, 0]))  # elbow is <= 0
    await left.move_to_joint_positions(JointPositions(values=[5, 0, 0, 0, 0, 0, 0]))
    assert x2ros.mode == aimdk.ARM_MODE


async def test_arm_stall(x2ros, monkeypatch):
    monkeypatch.setattr(arm, "STALL_TIMEOUT_S", 0.2)
    x2ros.set_mode(aimdk.ARM_MODE)
    x2ros.track = False
    left = make(arm.X2LeftArm, **FAST)
    with pytest.raises(RuntimeError, match="stopped"):
        await left.move_to_joint_positions(JointPositions(values=[5, 0, 0, 0, 0, 0, 0]))
    assert not await left.is_moving()


async def test_head_move(x2ros):
    x2ros.set_mode(aimdk.HEAD_MODE)
    head = make(arm.X2Head, **FAST)
    await head.move_to_joint_positions(JointPositions(values=[10, -5]))
    assert x2ros.published_on(aimdk.UPPER_BODY_TOPIC)[-1].head_pos == pytest.approx([math.radians(10), math.radians(-5)])
    one = make(arm.X2Head, variant="ultra", **FAST)
    assert len((await one.get_joint_positions()).values) == 1


async def test_waist_and_legs_are_read_only(x2ros):
    x2ros.set_mode(aimdk.ARM_MODE)
    for cls in (arm.X2Waist, arm.X2LeftLeg, arm.X2RightLeg):
        a = make(cls)
        with pytest.raises(PermissionError):
            await a.move_to_joint_positions(JointPositions(values=[0] * len(a.joint_names)))
    with pytest.raises(ValueError):
        make(arm.X2Waist, read_only=False)


async def test_release_and_set_mode(x2ros):
    x2ros.set_mode(aimdk.ARM_MODE)
    left = make(arm.X2LeftArm, **FAST)
    await left.move_to_joint_positions(JointPositions(values=[5, 0, 0, 0, 0, 0, 0]))
    assert aimdk.upper_body().streaming
    robot = make(x2.X2)
    await robot.do_command({"command": "set_mode", "mode": "STAND_DEFAULT"})
    assert not aimdk.upper_body().streaming
    assert x2ros.mode == "STAND_DEFAULT"


# --- grippers ---


async def test_gripper(x2ros):
    x2ros.set_mode(aimdk.ARM_MODE)
    x2ros.holding = True
    g = make(gripper.X2RightGripper)
    assert await g.grab()
    last = x2ros.published_on(aimdk.UPPER_BODY_TOPIC)[-1]
    assert last.hand_sub_mode == aimdk.HAND_CLAW and last.hand_pos == [1.0, 0.0]
    assert (await g.is_holding_something()).is_holding_something
    await g.open()
    assert x2ros.published_on(aimdk.UPPER_BODY_TOPIC)[-1].hand_pos == [1.0, 1.0]
    assert (await g.do_command({"command": "state"}))["state"] == "reached"


@pytest.mark.parametrize("attrs,targets", [({}, (0.0, 0.5, 1.0)), ({"open_position": 0.9, "closed_position": 0.1}, (0.1, 0.5, 0.9))])
async def test_gripper_percent_open(x2ros, attrs, targets):
    x2ros.set_mode(aimdk.ARM_MODE)
    g = make(gripper.X2RightGripper, **attrs)
    assert (await g.get_properties()).percent_open_supported
    for p, position in zip((0.0, 0.5, 1.0), targets):
        await g.set_percent_open(p)
        assert aimdk.upper_body().claw["right"] == pytest.approx(position)
        assert await g.get_percent_open() == pytest.approx(p)
        assert not await g.is_moving()
    for bad in (-0.1, 1.1, float("nan")):
        with pytest.raises(ValueError):
            await g.set_percent_open(bad)
    assert aimdk.upper_body().claw["right"] == pytest.approx(targets[-1])


async def test_gripper_get_percent_open(x2ros, monkeypatch):
    g = make(gripper.X2RightGripper, open_position=0.9, closed_position=0.1)
    for position, want in ((0.3, 0.25), (0.95, 1.0), (0.05, 0.0)):
        monkeypatch.setattr(g, "_state", lambda position=position: Bag(position=position, state=0))
        assert await g.get_percent_open() == pytest.approx(want)
    g.closed_position = 0.9
    assert await g.get_percent_open() == 1.0  # open and closed are the same place
    monkeypatch.setattr(g, "_state", lambda: None)
    with pytest.raises(RuntimeError, match="claw state"):
        await g.get_percent_open()


async def test_gripper_new_target_replaces_move(x2ros, monkeypatch):
    x2ros.set_mode(aimdk.ARM_MODE)
    g = make(gripper.X2RightGripper, settle_sec=10)
    monkeypatch.setattr(g, "_state", lambda: Bag(position=0.5, state=1))  # the claw never settles
    first = asyncio.create_task(g.set_percent_open(1.0))
    await asyncio.sleep(0.1)
    assert await g.is_moving()
    second = asyncio.create_task(g.set_percent_open(0.0))
    assert await asyncio.wait_for(first, 1.0) is None
    await asyncio.sleep(0.05)
    assert not second.done() and aimdk.upper_body().claw["right"] == 0.0
    await g.stop()
    await asyncio.wait_for(second, 1.0)
    assert aimdk.upper_body().claw["right"] == 0.5  # stop holds where the claw is
    monkeypatch.setattr(g, "_state", lambda: Bag(position=0.5, state=0))
    assert not await g.is_moving()


async def test_gripper_set_position_deprecated(x2ros, monkeypatch):
    x2ros.set_mode(aimdk.ARM_MODE)
    warned = []
    monkeypatch.setattr(gripper.LOGGER, "warning", lambda *args: warned.append(args))
    g = make(gripper.X2RightGripper)
    for _ in range(2):
        assert await g.do_command({"command": "set_position", "position": 0.25}) == {"position": 0.25}
        assert aimdk.upper_body().claw["right"] == 0.25
    assert len(warned) == 1 and "SetPercentOpen" in warned[0][0]


# --- base ---


async def test_base_velocity(x2ros):
    b = make(base.X2Base)
    await b.set_velocity(Vector3(x=-200, y=300, z=0), Vector3(x=0, y=0, z=30))
    assert await b.is_moving()
    for _ in range(50):
        if x2ros.published_on(base.TOPIC):
            break
        await asyncio.sleep(0.01)
    msg = x2ros.published_on(base.TOPIC)[-1]
    assert (msg.forward_velocity, msg.lateral_velocity) == pytest.approx((0.3, 0.2))
    assert msg.angular_velocity == pytest.approx(math.radians(30))
    await b.stop()
    assert not await b.is_moving()
    await asyncio.sleep(0.4)
    assert not base.velocity_stream().streamer.running
    assert x2ros.published_on(base.TOPIC)[-1].forward_velocity == 0.0


async def test_base_needs_walk_mode_and_moves_straight(x2ros):
    x2ros.set_mode("PASSIVE_DEFAULT")
    b = make(base.X2Base)
    with pytest.raises(RuntimeError, match="STAND_DEFAULT"):
        await b.set_power(Vector3(x=0, y=0.5, z=0), Vector3(x=0, y=0, z=0))
    x2ros.set_mode("LOCOMOTION_DEFAULT")
    await b.move_straight(100, 500)  # 0.2 s at 0.5 m/s
    await asyncio.sleep(0.1)
    fwd = [m.forward_velocity for m in x2ros.published_on(base.TOPIC)]
    assert 0.5 in fwd and fwd[-1] == 0.0
    assert not await b.is_moving()


async def test_existing_input_source_is_modified_then_enabled(x2ros):
    x2ros.registered_sources.add(aimdk.input_source_name())
    await aimdk.ensure_input_source()
    actions = [r.action.value for s, r in x2ros.calls if s == aimdk.SRV_SET_INPUT[0]]
    assert actions == [1001, 1002, 2001]


# --- cameras, lidar, IMU ---


def _jpeg():
    out = io.BytesIO()
    Image.new("RGB", (4, 2), (255, 0, 0)).save(out, format="JPEG")
    return out.getvalue()


async def test_camera_compressed_and_raw(x2ros):
    src = camera.CAMERAS["stereo_left"]
    x2ros.messages[src.compressed] = Bag(format="jpeg", data=_jpeg(), header=Bag(stamp=Bag(sec=5, nanosec=0)))
    c = make(camera.X2Camera, camera="stereo_left")
    images, meta = await c.get_images()
    assert images[0].mime_type == CameraMimeType.JPEG and meta.captured_at.seconds == 5

    raw = bytes([10, 20, 30] * 8)
    x2ros.messages[src.image] = Bag(encoding="bgr8", width=4, height=2, step=12, data=raw, header=Bag(stamp=Bag(sec=0, nanosec=0)))
    c = make(camera.X2Camera, camera="stereo_left", compressed=False)
    images, _ = await c.get_images()
    px = Image.open(io.BytesIO(images[0].data)).convert("RGB").getpixel((0, 0))
    assert abs(px[0] - 30) < 8 and abs(px[2] - 10) < 8

    x2ros.messages[src.info] = Bag(width=4, height=2, k=[100.0, 0, 2.0, 0, 101.0, 1.0, 0, 0, 1], d=[0.1, 0.0], distortion_model="plumb_bob")
    props = await c.get_properties()
    assert props.intrinsic_parameters.focal_y_px == 101.0 and props.distortion_parameters.model == "plumb_bob"


async def test_depth_camera(x2ros):
    src = camera.CAMERAS["rgbd_depth"]
    data = struct.pack("<4H", 1, 2, 3, 1000)
    stamp = Bag(stamp=Bag(sec=0, nanosec=0))
    x2ros.messages[src.image] = Bag(encoding="16UC1", width=2, height=2, step=4, data=data, is_bigendian=0, header=stamp)
    c = make(camera.X2Camera, camera="rgbd_depth")
    images, _ = await c.get_images()
    assert images[0].mime_type == CameraMimeType.VIAM_RAW_DEPTH
    body = images[0].data
    assert body[:8] == b"DEPTHMAP" and struct.unpack(">QQ", body[8:24]) == (2, 2)
    assert struct.unpack(">4H", body[24:]) == (1, 2, 3, 1000)


async def test_rgbd_head_falls_back_to_depthcam(x2ros):
    feeds = camera.RGBD["head"]
    stamp = Bag(stamp=Bag(sec=7, nanosec=0))
    x2ros.messages[feeds["color"][1].topic] = Bag(format="jpeg", data=_jpeg(), header=stamp)
    png = io.BytesIO()
    depth = Image.new("I;16", (2, 2))
    depth.putdata([1, 2, 3, 1000])
    depth.save(png, format="PNG")
    x2ros.messages[feeds["depth"][1].topic] = Bag(format="png16", data=png.getvalue(), header=stamp)
    c = make(camera.X2Camera, camera="head", timeout_ms=200)
    images, _ = await c.get_images()
    by_name = {i.name: i for i in images}
    assert by_name["color"].mime_type == CameraMimeType.JPEG
    body = by_name["depth"].data
    assert by_name["depth"].mime_type == CameraMimeType.VIAM_RAW_DEPTH and struct.unpack(">QQ", body[8:24]) == (2, 2)
    assert struct.unpack(">4H", body[24:]) == (1, 2, 3, 1000)
    images, _ = await c.get_images(filter_source_names=["depth"])
    assert [i.name for i in images] == ["depth"]

    # The robot's own driver wins when it publishes.
    raw = struct.pack("<4H", 5, 6, 7, 8)
    x2ros.messages[feeds["depth"][0].topic] = Bag(encoding="16UC1", width=2, height=2, step=4, data=raw, is_bigendian=0, header=stamp)
    images, _ = await c.get_images(filter_source_names=["depth"])
    assert struct.unpack(">4H", images[0].data[24:]) == (5, 6, 7, 8)


async def test_lidar(x2ros):
    fields = [Bag(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(["x", "y", "z", "intensity"])]
    data = struct.pack("<4f", 1.0, 2.0, 3.0, 9.0) + struct.pack("<4f", float("nan"), 0, 0, 0)
    x2ros.messages[lidar.TOPIC] = Bag(
        fields=fields, point_step=16, width=2, height=1, row_step=32, data=data, is_bigendian=False, header=Bag(frame_id="lidar")
    )
    pcd, mime = await make(lidar.X2Lidar).get_point_cloud()
    assert mime == CameraMimeType.PCD and b"POINTS 1" in pcd


async def test_lidar_images_are_drawn_in_the_torso_axes(x2ros):
    # In the lidar's own frame, which is on its side: 3 m ahead is +X, 3 m to the left is +Z, and the
    # floor 2 m ahead and 1 m down is +Y.
    fields = [Bag(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(["x", "y", "z", "intensity"])]
    pts = [(3.0, 0.0, 0.0), (0.0, 0.0, 3.0), (2.0, 1.0, 0.0)]
    data = b"".join(struct.pack("<4f", x, y, z, 1.0) for x, y, z in pts)
    x2ros.messages[lidar.TOPIC] = Bag(
        fields=fields,
        point_step=16,
        width=len(pts),
        height=1,
        row_step=16 * len(pts),
        data=data,
        is_bigendian=False,
        header=Bag(frame_id="lidar"),
    )
    lid = make(lidar.X2Lidar, image_size_px=200, image_range_m=10)
    images, _ = await lid.get_images(filter_source_names=["chest-top"])
    top = np.asarray(Image.open(io.BytesIO(images[0].data))).astype(int)

    def lit(row, col):
        return top[row - 1 : row + 2, col - 1 : col + 2].sum() > 100

    # 10 m over 100 px: ahead lands 30 px above the center, the left point 30 px left of it, and the
    # floor point 20 px above it, straight ahead. In the lidar's own axes the left point would sit on
    # the center and the floor point 10 px left of straight ahead.
    assert lit(70, 100) and lit(100, 70) and lit(80, 100)
    assert not lit(80, 90)


async def test_lidar_point_times(x2ros):
    # the layout the X2's lidar sends: 32 bytes a point, with the nanoseconds since the scan began as a double
    names = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 16, 7), ("ring", 20, 4), ("timestamp", 24, 8)]
    fields = [Bag(name=n, offset=o, datatype=d, count=1) for n, o, d in names]

    def point(x, intensity, ns):
        return struct.pack("<3f4xfH2xd", x, 0.0, 0.0, intensity, 3, ns)

    # out of order, and with a point the lidar could not range in between
    data = point(2.0, 20.0, 95_000_000.0) + point(float("nan"), 0.0, 60_000_000.0) + point(1.0, 10.0, 5_000_000.0)
    x2ros.messages[lidar.TOPIC] = Bag(
        fields=fields, point_step=32, width=3, height=1, row_step=96, data=data, is_bigendian=False, header=Bag(frame_id="lidar")
    )
    pcd, _ = await make(lidar.X2Lidar, point_times=True).get_point_cloud()
    header, body = pcd.split(b"DATA binary\n")
    assert b"FIELDS x y z intensity time" in header and b"POINTS 2" in header
    rows = [struct.unpack_from("<5f", body, 20 * i) for i in range(2)]
    # sorted by time, counted in seconds from the first point that was kept
    assert rows[0] == pytest.approx((1.0, 0.0, 0.0, 10.0, 0.0))
    assert rows[1] == pytest.approx((2.0, 0.0, 0.0, 20.0, 0.090))
    # off unless asked for, so nothing changes for a consumer that does not know the field
    pcd, _ = await make(lidar.X2Lidar).get_point_cloud()
    assert b"FIELDS x y z intensity\n" in pcd


async def test_lidar_times_for_one_request(x2ros):
    names = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 16, 7), ("ring", 20, 4), ("timestamp", 24, 8)]
    fields = [Bag(name=n, offset=o, datatype=d, count=1) for n, o, d in names]

    def point(x, intensity, ns):
        return struct.pack("<3f4xfH2xd", x, 0.0, 0.0, intensity, 3, ns)

    data = point(2.0, 20.0, 95_000_000.0) + point(1.0, 10.0, 5_000_000.0)
    x2ros.messages[lidar.TOPIC] = Bag(
        fields=fields,
        point_step=32,
        width=2,
        height=1,
        row_step=64,
        data=data,
        is_bigendian=False,
        header=Bag(frame_id="lidar", stamp=Bag(sec=1_700_000_000, nanosec=250_000_000)),
    )
    plain = make(lidar.X2Lidar)
    # a caller that asks gets the times and the stamp, on a lidar that is not set up to send them
    pcd, _ = await plain.get_point_cloud(extra={"point_times": True, "stamp": True})
    header, body = pcd.split(b"DATA binary\n")
    # the first point was measured 5 ms after the scan began
    assert header.startswith(b"# stamp_ns 1700000000255000000\nVERSION .7\n")
    assert b"FIELDS x y z intensity time" in header
    assert struct.unpack_from("<5f", body, 20)[4] == pytest.approx(0.090)
    # the stamp alone leaves the points as they were
    pcd, _ = await plain.get_point_cloud(extra={"stamp": True})
    assert pcd.startswith(b"# stamp_ns 1700000000255000000\n") and b"FIELDS x y z intensity\n" in pcd
    # and the next caller, who did not ask, gets neither
    pcd, _ = await plain.get_point_cloud()
    assert pcd.startswith(b"VERSION .7\n") and b"FIELDS x y z intensity\n" in pcd
    # a request can also turn the times off on a lidar that sends them by default
    pcd, _ = await make(lidar.X2Lidar, point_times=True).get_point_cloud(extra={"point_times": False})
    assert b"FIELDS x y z intensity\n" in pcd
    # a message with no header stamp gets no comment
    x2ros.messages[lidar.TOPIC].header = Bag(frame_id="lidar")
    pcd, _ = await plain.get_point_cloud(extra={"stamp": True})
    assert pcd.startswith(b"VERSION .7\n")


async def test_movement_sensor(x2ros):
    x2ros.messages[movement_sensor.IMUS["torso"]] = Bag(
        orientation=Bag(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)),
        angular_velocity=Bag(x=0.0, y=0.0, z=1.0),
        linear_acceleration=Bag(x=0.0, y=0.0, z=9.8),
    )
    s = make(movement_sensor.X2MovementSensor)
    o = await s.get_orientation()
    assert o.o_z == pytest.approx(1.0) and o.theta == pytest.approx(90.0)
    assert (await s.get_angular_velocity()).z == pytest.approx(math.degrees(1.0))
    with pytest.raises(NotImplementedError):
        await s.get_position()
    x2ros.messages[movement_sensor.GNSS_TOPIC] = Bag(status=Bag(status=0), latitude=40.0, longitude=-73.0, altitude=10.0)
    s = make(movement_sensor.X2MovementSensor, gnss=True)
    pos, alt = await s.get_position()
    assert pos.latitude == 40.0 and alt == 10.0
    assert (await s.get_properties()).orientation_supported


async def test_movement_sensor_without_orientation(x2ros):
    # what the IMU inside the lidar sends: rates and acceleration, and the identity where an orientation would be
    x2ros.messages[movement_sensor.IMUS["lidar"]] = Bag(
        orientation=Bag(x=0.0, y=0.0, z=0.0, w=1.0),
        angular_velocity=Bag(x=0.0, y=0.0, z=0.5),
        linear_acceleration=Bag(x=9.7, y=0.0, z=1.5),
    )
    s = make(movement_sensor.X2MovementSensor, imu="lidar")
    assert not (await s.get_properties()).orientation_supported
    with pytest.raises(NotImplementedError):
        await s.get_orientation()
    assert (await s.get_linear_acceleration()).x == pytest.approx(9.7)


async def test_leg_odometry(x2ros):
    x2ros.messages[odometry.TOPIC] = Bag(
        pose=Bag(pose=Bag(orientation=Bag(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)))),
        twist=Bag(twist=Bag(linear=Bag(x=0.3, y=-0.05, z=0.0), angular=Bag(x=0.0, y=0.0, z=0.5))),
    )
    s = make(odometry.X2LegOdometry)
    v = await s.get_linear_velocity()
    # the robot faces +Y of leg_odom here, and the message gives the velocity in leg_odom. moving
    # along -Y of leg_odom at 0.05 is moving backwards, and +X of leg_odom at 0.3 is moving right.
    assert (v.x, v.y, v.z) == pytest.approx((-0.05, -0.3, 0.0), abs=1e-9)
    assert (await s.get_angular_velocity()).z == pytest.approx(math.degrees(0.5))
    o = await s.get_orientation()
    assert o.o_z == pytest.approx(1.0) and o.theta == pytest.approx(90.0)
    props = await s.get_properties()
    assert props.linear_velocity_supported and props.angular_velocity_supported and props.orientation_supported
    assert not props.position_supported and not props.linear_acceleration_supported
    readings = await s.get_readings()
    assert readings["linear_velocity"].y == pytest.approx(-0.3)
    with pytest.raises(NotImplementedError):
        await s.get_position()
    with pytest.raises(NotImplementedError):
        await s.get_linear_acceleration()


# --- whole robot ---


async def test_x2_status_and_commands(x2ros):
    robot = make(x2.X2)
    st = await robot.do_command({"command": "status"})
    assert st["mode"] == "STAND_DEFAULT" and st["fsm_state"] == "stable" and st["body_pose"] == "stand"
    assert st["joint_domains"]["arm"] == "ok"
    with pytest.raises(ValueError):
        await robot.do_command({"command": "set_mode", "mode": "FLY"})
    states = await robot.do_command({"command": "joint_states", "groups": ["head"]})
    assert set(states) == set(aimdk.GROUP_JOINTS["head"])

    x2ros.services[aimdk.SRV_SET_ACTION[0]] = lambda req: Bag(response=Bag(header=Bag(code=6), status=Bag(value=0)))
    with pytest.raises(RuntimeError, match="SecureLevelForbid"):
        await robot.do_command({"command": "set_mode", "mode": "JOINT_DEFAULT"})

    seen = {}

    def preset(req):
        seen["motion"], seen["area"] = req.motion.value, req.area.value
        return Bag(response=Bag(header=Bag(code=0), state=Bag(value=1), task_id=7))

    x2ros.services[aimdk.SRV_PRESET[0]] = preset
    out = await robot.do_command({"command": "preset_motion", "motion": "wave", "arm": "left"})
    assert seen == {"motion": 1002, "area": 1} and out["code"] == 0


async def test_x2_ros_graph(x2ros):
    robot = make(x2.X2)
    out = await robot.do_command({"command": "ros_graph", "prefix": "/aima"})
    assert "environment" in out and "aimdk_msgs" in out["environment"]
    assert all(t.startswith("/aima") for t in out["topics"])
    assert out["nodes"] == ["/fake"]


async def test_x2_ros_stats(x2ros):
    # the fake backend does not count, so this only checks the command is there
    robot = make(x2.X2)
    assert await robot.do_command({"command": "ros_stats"}) == {"read": {}}
    assert await robot.do_command({"command": "ros_stats", "seconds": 0.01}) == {"read": {}, "rates": {}}


# --- voice assistant ---


def agent_requests(x2ros):
    sent = [req.contents.properties for service, req in x2ros.calls if service == aimdk.SRV_SET_AGENT[0]]
    return [(p.key.value, p.value) for props in sent for p in props]


async def test_voice_assistant_switch(x2ros):
    sw = make(voice.X2VoiceAssistant)
    sw._startup.join(5)
    # Configuring the switch turns the assistant off; the agent still provides microphone audio.
    assert x2ros.agent_run_mode == "only_voice"
    assert await sw.get_number_of_positions() == (3, ["no_voice", "only_voice", "normal"])
    assert await sw.get_position() == 1

    await sw.set_position(2)
    assert x2ros.agent_run_mode == "normal" and await sw.get_position() == 2
    await sw.set_position(0)
    assert x2ros.agent_run_mode == "no_voice" and await sw.get_position() == 0
    with pytest.raises(ValueError):
        await sw.set_position(3)
    assert agent_requests(x2ros) == [(2, "only_voice"), (2, "normal"), (2, "no_voice")]

    on = make(voice.X2VoiceAssistant, default_mode="normal")
    on._startup.join(5)
    assert x2ros.agent_run_mode == "normal" and await on.get_position() == 2
    with pytest.raises(ValueError, match="default_mode"):
        make(voice.X2VoiceAssistant, default_mode="off")


async def test_voice_assistant_refused_or_missing(x2ros):
    sw = make(voice.X2VoiceAssistant)
    sw._startup.join(5)
    x2ros.services[aimdk.SRV_SET_AGENT[0]] = lambda req: Bag(header=Bag(header=Bag(code=0), status=Bag(value=2), message="busy"))
    with pytest.raises(RuntimeError, match="busy"):
        await sw.set_position(2)
    # The position is the mode the agent last accepted.
    assert await sw.get_position() == 1

    # The X2 EDU has no voice agent: the switch still configures, and says why it has no position.
    del x2ros.services[aimdk.SRV_SET_AGENT[0]]
    edu = make(voice.X2VoiceAssistant)
    edu._startup.join(5)
    with pytest.raises(RuntimeError, match="not available"):
        await edu.get_position()


# --- power ---


async def test_power_sensor(x2ros):
    from agibot_x2 import power_sensor

    x2ros.messages[power_sensor.PMU_TOPIC] = Bag(
        battery_pack_voltage=50.0,
        battery_voltage=49.8,
        battery_current=-4.0,
        battery_output_power=200.0,
        battery_remaining_capacity_percentage=81,
        battery_remaining_capacity=12000,
        battery_temperature=31.0,
        bms_status_bits=(1 << 2) | (1 << 8),
        pmu_bool_status=(1 << 0) | (1 << 6),
        bus_48v_voltage=48.1,
    )
    s = make(power_sensor.X2PowerSensor)
    assert await s.get_voltage() == (50.0, False)
    assert await s.get_current() == (4.0, False)
    assert await s.get_power() == pytest.approx(200.0)
    assert await s.get_battery_percent() == (81.0, False)
    r = await s.get_readings()
    assert r["charging"] is False
    assert r["battery_faults"] == ["battery_under_voltage"]
    assert r["pmu_faults"] == ["bus_48v_over_current"]
    raw = await s.do_command({"command": "raw"})
    assert raw["pmu"]["bms_flags"] == ["discharge", "battery_under_voltage"]

    x2ros.messages[power_sensor.PMU_TOPIC] = Bag(
        battery_pack_voltage=0.0, battery_voltage=52.0, battery_current=3.0, battery_remaining_capacity_percentage=40, bms_status_bits=1
    )
    assert await s.get_voltage() == (52.0, False)
    assert await s.get_current() == (-3.0, False)
    assert await s.get_battery_percent() == (40.0, True)


async def test_move_fails_when_remote_has_control(x2ros):
    x2ros.set_mode(aimdk.HEAD_MODE)
    x2ros.services[aimdk.SRV_GET_INPUT[0]] = lambda req: Bag(input_source=Bag(name="rc", priority=80, timeout=200))
    head = make(arm.X2Head, **FAST)
    with pytest.raises(RuntimeError, match="remote controller"):
        await head.move_to_joint_positions(JointPositions(values=[5, 0]))
    assert not x2ros.published_on(aimdk.UPPER_BODY_TOPIC)
    x2ros.services[aimdk.SRV_GET_INPUT[0]] = lambda req: Bag(input_source=Bag(name=aimdk.input_source_name(), priority=40, timeout=1000))
    await head.move_to_joint_positions(JointPositions(values=[5, 0]))
