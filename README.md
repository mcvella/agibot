# Module agibot

Viam module for AgiBot robots:

- the [AgiBot G2](https://www.agibot.com/) (Genie 02) wheeled humanoid, built on the AgiBot GDK
  ([docs](https://roboincdev.github.io/d1-max-sdk-documentation/gdk/index.html)); see [AgiBot G2](#agibot-g2)
- the [AgiBot X2](https://x2-aimdk.agibot.com/en/latest/about_agibot_X2/part_name.html) walking humanoid,
  built on the X2 AimDK's ROS 2 interfaces; see [AgiBot X2](#agibot-x2)
- the AgiBot D2 Max quadruped, built on the D2 AimDK's ROS 2 interfaces; see [AgiBot D2 Max](#agibot-d2-max).
  Its models have not been run on a robot yet

The module is written in Python because the GDK only has Python and C++ bindings (plus ROS 2), and the
AimDK is ROS 2.

# AgiBot G2

## Models

- [`viam:agibot:g2`](viam_agibot_g2.md) - Generic component: whole-body status and errors, raw joint control, SLAM, maps and navigation
- [`viam:agibot:g2-left-arm`](viam_agibot_g2-arm.md) - Left 7-DoF arm
- [`viam:agibot:g2-right-arm`](viam_agibot_g2-arm.md) - Right 7-DoF arm
- [`viam:agibot:g2-head`](viam_agibot_g2-arm.md) - 3-DoF head (neck)
- [`viam:agibot:g2-body`](viam_agibot_g2-arm.md) - 5-DoF waist and legs; frame parent for the arms and head
- [`viam:agibot:g2-left-gripper`](viam_agibot_g2-gripper.md) - Left end effector
- [`viam:agibot:g2-right-gripper`](viam_agibot_g2-gripper.md) - Right end effector
- [`viam:agibot:g2-camera`](viam_agibot_g2-camera.md) - One of the G2's cameras: the head RGB-D camera (color, depth and point clouds), the head stereo pair, or a gripper camera
- [`viam:agibot:g2-lidar`](viam_agibot_g2-lidar.md) - Point clouds from the front, back or chest lidar
- [`viam:agibot:g2-movementsensor`](viam_agibot_g2-movementsensor.md) - Heading and velocity from AgiBot's chassis odometry, plus IMU
- [`viam:agibot:g2-power`](viam_agibot_g2-power.md) - Battery level, voltage, current and charging status
- [`viam:agibot:g2-ultrasonic`, `viam:agibot:g2-ultrasonic-camera`](viam_agibot_g2-ultrasonic.md) - One of the chassis's ultrasonic radars, as a distance sensor or as a one-point cloud for obstacle avoidance
- [`viam:agibot:g2-base`](viam_agibot_g2-base.md) - Chassis velocity control; moves and spins are timed velocity drives
- [`viam:agibot:g2-face`](viam_agibot_g2-face.md) - Shows text, images or a video on the face screen; runs on the G2's speech box, not the main computer

## Where it runs

Run viam-server on the G2 itself (the GDK's "local deployment"), or on a PC with the GDK installed
("hybrid deployment", `curl -sSL http://10.42.1.101:8849/install.sh | bash`).

`run.sh` loads the GDK's `env.sh` before starting, from the first of these that exists:

1. `$AGIBOT_GDK_ENV`
2. `/home/agi/app/env.sh`
3. `$HOME/app/env.sh`
4. `/home/agi/.cache/agibot/app/env.sh`
5. `$HOME/.cache/agibot/app/env.sh`

It then makes a virtualenv with `--system-site-packages` (so `agibot_gdk` from the GDK stays importable)
in the module's data directory and installs `requirements.txt` into it. Set `AGIBOT_PYTHON` to use a
different interpreter than `python3`; it has to be the Python version the GDK was built for.

## Example fragment

[`g2_fragment_example.json`](g2_fragment_example.json) configures every model. The arms, head, body and
grippers have frames, so they connect in the frame system:

```
world
└── base                 chassis, on the ground (base_link)
    └── body             waist and legs; its end is arm_base_link (the shoulders)
        ├── arm-left     arm_base_link → left flange (arm_l_end_link)
        │   └── gripper-left   gripper center, 143 mm past the flange
        ├── arm-right    arm_base_link → right flange (arm_r_end_link)
        │   └── gripper-right
        └── head         neck (body_link5 → head_link3)
```

The cameras, lidars and IMU have no frames in the example: the description this module uses has
no camera or lidar mounting offsets.

## Kinematics

The arm, head and body kinematics come from Genie Sim's `G2_crsB_omnipicker.urdf`
([AgibotTech/genie_sim](https://github.com/AgibotTech/genie_sim), MPL-2.0), split into one chain per
model by `tools/extract_chain.py` (`make kinematics`). See [`third_party/genie_sim`](third_party/genie_sim).
On a G2 with omnipicker grippers, body plus arm forward kinematics from this description match the
flange poses the robot's own motion controller reports to within 0.1 mm (`test_chains_match_robot`).
Other G2 revisions differ in joint coordinates (Genie Sim's `G2_NO_GRIPPER.urdf` puts the flanges
about 650 mm lower), so check the chains against your robot.

The description has no meshes, so each chain carries one collision box per link for motion
planning, sized in `tools/g2_geometry.json`. The example fragment adds boxes for the chassis and
grippers. Each arm model accepts a `model_path` to use your own URDF.

For Viam's 3D viewer the arm models also serve one GLB per link from `get_3d_models`
(`src/agibot_g2/meshes/`), made by `tools/build_g2_meshes.py` from AgiBot's G2 MuJoCo model
(`G2_t2v2_crsB` with omnipicker grippers), decimated to about 4 MB in all. The viewer draws a
link's model at its collider, so each GLB is in its link's box frame, and links whose box would be
empty (base_link, body_link3, head_link2, the arms' links 2, 4 and 6) carry a 2 cm anchor box. The
chassis and wheels are drawn on the body's `base_link`, and each gripper (closed) on its arm's
`link7`. Rebuild them after changing the chains:

```sh
make kinematics
python3 tools/build_g2_meshes.py path/to/G2_mujoco/g2.xml src/agibot_g2/meshes
```

`tools/compare_mujoco.py` checks the chains against that MuJoCo model. They match exactly (body,
head, and both arms out to the gripper base); the MuJoCo joint limits are wider (2° on every arm
joint, and the head and waist pitch by more), and its hand cameras are turned 90° about the flange
from the fragment's calibrated (and image-checked) ones.

# AgiBot X2

## Models

- [`viam:agibot:x2`](viam_agibot_x2.md) - Generic component: status, motion modes, preset motions, joint states
- [`viam:agibot:x2-left-arm`](viam_agibot_x2-arm.md) - Left 7-DoF arm
- [`viam:agibot:x2-right-arm`](viam_agibot_x2-arm.md) - Right 7-DoF arm
- [`viam:agibot:x2-head`](viam_agibot_x2-arm.md) - Head: yaw (X2 Ultra) or yaw and pitch (X2 Ultra -N)
- [`viam:agibot:x2-waist`](viam_agibot_x2-arm.md) - 3-DoF waist, state only; frame parent for the arms and head
- [`viam:agibot:x2-left-leg`](viam_agibot_x2-arm.md), [`viam:agibot:x2-right-leg`](viam_agibot_x2-arm.md) - 6-DoF legs, state only
- [`viam:agibot:x2-left-gripper`](viam_agibot_x2-gripper.md), [`viam:agibot:x2-right-gripper`](viam_agibot_x2-gripper.md) - OmniPicker claws
- [`viam:agibot:x2-camera`](viam_agibot_x2-camera.md) - RGB-D color or depth, stereo left or right, or rear head camera
- [`viam:agibot:x2-lidar`](viam_agibot_x2-lidar.md) - Chest lidar point clouds
- [`viam:agibot:x2-movementsensor`](viam_agibot_x2-movementsensor.md) - IMU, plus GNSS position
- [`viam:agibot:x2-leg-odometry`](viam_agibot_x2-leg-odometry.md) - linear and angular velocity from the legs
- [`viam:agibot:x2-power`](viam_agibot_x2-power.md) - Battery level, voltage, current and charging status
- [`viam:agibot:x2-base`](viam_agibot_x2-base.md) - Walking through locomotion velocity commands
- [`viam:agibot:x2-voice-assistant`](viam_agibot_x2-voice-assistant.md) - Switch for AgiBot's voice assistant (X2 Ultra), off by default

The X2 EDU has no cameras, lidar, GNSS or head and doesn't support end effectors, so only the `x2`,
arm (not head), base, IMU and power models apply to it. It has no voice assistant either.

## Where it runs

The X2's AimDK is ROS 2 Humble (Ubuntu 22.04). AgiBot doesn't allow user programs on the motion control
unit (PC1). Run viam-server either:

- in the `aimdk-dev` container on the X2 Ultra's development unit (the only option there from AimDK
  v1.2.0), or
- on a PC or compute pack wired to the robot (static IP `10.0.1.2/24`), with ROS 2 Humble and the AimDK
  workspace built (`cd ~/aimdk && colcon build`), using the same `ROS_DOMAIN_ID` and DDS settings as the
  robot.

`run.sh` sources `/opt/ros/$ROS_DISTRO/setup.bash` (default `humble`; or `$AIMDK_ROS_SETUP`) and the first
AimDK workspace `install/local_setup.bash` it finds: `$AIMDK_SETUP`, then `$AIMDK_WS/install/local_setup.bash`,
then `aimdk*` workspaces under `$HOME`, `/home/*`, `/home/*/*` and `/opt`. viam-server usually runs as root, so
set `AIMDK_SETUP` or `AIMDK_WS` in the module's `env` if your workspace is elsewhere. The AimDK version has to
match the robot's firmware. The `x2` component's `ros_graph` command shows what the module found.
If none is found, it uses the `aimdk_msgs` the robot firmware ships prebuilt in `/agibot/software/common`
(`$AIMDK_FIRMWARE_PREFIX`), which is what an X2 development unit (PC2) has.

From X2 firmware v1.2.0 the motion control unit (PC1, `10.0.1.40`) uses a Fast DDS discovery server
instead of multicast, so a ROS node on PC2 can't see it unless it is a client of that server. Set
`"ROS_DISCOVERY_SERVER": "10.0.1.40:11811"` in the module's `env`. Firmware that still uses multicast doesn't
need it.

The module makes one ROS node (`viam_agibot_x2`) for its publishers and service calls, and a second
(`viam_agibot_x2_reader`) that holds its subscriptions and is never spun. With `ROS_DISCOVERY_SERVER` set it
makes the same pair again (`..._local`, `..._local_reader`) in a context that discovers by multicast, since
the robot's sensor topics are only found that way. All of them are made once, when the first X2 component
starts. It subscribes to each topic only when a component first needs it. No callback runs for a message: the ROS layer keeps the newest one of each topic and the module takes
and unpacks it when a component asks. Running a callback for every message kept the module busy enough
that every call to it waited its turn behind them. Set
`"AIMDK_SUBSCRIPTIONS": "callback"` in the module's `env` to go back to a callback per message. The `x2`
component's `ros_stats` command shows what has been read, and with `seconds` how fast each topic delivers.

AgiBot warns against starting many ROS nodes at once while the robot is standing or walking, and against
pulling raw camera streams across computers.

The robot's DDS library prints a warning for every piece of a large message from a publisher it has not
discovered, thousands of lines a second on a running X2, and viam-server logs each line a module prints.
The module therefore lets the first three lines of a kind through each minute and reports how many more
it held back. Set `"AIMDK_STDOUT": "all"` in the module's `env` to see every line.

## Motion modes and safety

The X2 takes arm commands only in `UPPERBODY_REMOTE_SPLIT`, head commands only in `HEAD_ONLY`, and
walking commands only in `STAND_DEFAULT`/`LOCOMOTION_DEFAULT`. Components fail with a clear message in
the wrong mode unless they have `auto_mode: true`; switch modes yourself with the `x2` component's
`set_mode` command. The arms, head and claws share one 50 Hz upper body command stream, and walking is a
separate 50 Hz velocity stream that stops on `stop` (the robot also stops on its own 200 ms after the last
command). The remote controller outranks this module.

## Example fragment

[`x2_fragment_example.json`](x2_fragment_example.json) configures every X2 Ultra -N model:

```
world
└── base                 the robot on the floor
    ├── waist            pelvis → torso (640 mm up: an approximate standing pelvis height)
    │   ├── arm-left     torso → left wrist
    │   │   └── gripper-left   claw center, about 130 mm past the wrist (approximate)
    │   ├── arm-right
    │   │   └── gripper-right
    │   ├── head         torso → head_pitch_link, where the head cameras mount
    │   │   ├── camera-head-color   RGB-D camera, its optical frame (+Z out of the lens)
    │   │   └── camera-head-depth   same mount
    │   ├── lidar        chest lidar, on the torso
    │   └── imu          the torso IMU
    ├── leg-left         pelvis → left ankle
    ├── leg-right
    └── leg-odometry     the pelvis, facing the way base_link does
```

The sensor mounts are AgiBot's, from the X2 Ultra -N description (v1.4.0): `lidar_chest_front_joint`
and `imu_in_torso_joint` on `torso_link`, and `rgbd_head_front_joint` on `head_pitch_link`, the links
the waist and head chains end at, so the lidar and IMU move with the waist and the cameras with the
head. The description has one mount for the RGB-D camera, which the color and depth components
share. On an X2 Ultra (v1.3.0) the lidar mount is the same and the RGB-D mount is within 3 mm of it.

The lidar is mounted on its side: the description turns its frame -90° about the forward axis, so its
own +Y points down and +Z to the left. Its point clouds are in that frame; its images are drawn in the
torso's axes.

Checked on an X2 Ultra -N standing still: with these frames the floor in the lidar's cloud is flat in
`base`, and the lidar sees about 100° side to side and 114° up and down, with no floor closer than
about 0.7 m in front. The floor comes out tilted about 4.5° because the standing robot leans forward
that much; the torso IMU and the lidar's own IMU measure the same lean. `base` is not tied to gravity,
so a consumer that needs level clouds has to level them with an IMU.

The `imu` component reads the `torso` topic, taken to be the description's torso IMU: on that robot
its gravity, placed on `torso_link`, matched the floor the lidar saw (4.6° against 4.5° of lean; 3.3°
if it were on the pelvis). Which IMU the `chest` topic reads is not documented, so it has no frame.

## Kinematics

The X2 kinematics come from AgiBot's official descriptions
([AgibotTech/agibot_x2_urdf](https://github.com/AgibotTech/agibot_x2_urdf), Mulan PSL v2), split into one
chain per model by `tools/extract_chain.py` (`make x2-kinematics`). See
[`third_party/agibot_x2_urdf`](third_party/agibot_x2_urdf). Set each arm model's `variant` to match the
nameplate on the back of the robot's neck: `ultra` for "X2 Ultra", `ultra_n` for "X2 Ultra -N" (the
default) and `edu` for "X2 EDU".

# AgiBot D2 Max

The D2 Max models use the ROS 2 interfaces of AgiBot's AimDK for the D2 Max. The robot is a quadruped
whose feet are driven wheels: they are the `foot` joints.

## Models

- [`viam:agibot:d2`](viam_agibot_d2.md) - Generic component: status, motion modes, docking, lights, joint states
- [`viam:agibot:d2-base`](viam_agibot_d2-base.md) - Walking through locomotion velocity commands
- [`viam:agibot:d2-camera`](viam_agibot_d2-camera.md) - Front color camera, or the left, right or rear time-of-flight depth camera
- [`viam:agibot:d2-leg`](viam_agibot_d2-leg.md) - One leg's joint angles and kinematics, read only, so the 3D scene shows the legs
- [`viam:agibot:d2-lidar`](viam_agibot_d2-lidar.md) - Front lidar point clouds (and the flagship's rear lidar)
- [`viam:agibot:d2-movementsensor`](viam_agibot_d2-movementsensor.md) - Torso IMU
- [`viam:agibot:d2-odometry`](viam_agibot_d2-odometry.md) - Linear and angular velocity from the legs
- [`viam:agibot:d2-power`](viam_agibot_d2-power.md) - Battery level, voltage, current and charging status

The D2 Max comes as a Standard, with one lidar and one computer, and a flagship, with a second lidar and
a second computer for user programs. The models are the same for both; the flagship's rear lidar is
`"lidar": "rear"` on a second `d2-lidar`.

## Where it runs

The D2's AimDK is ROS 2 Humble (Ubuntu 22.04). On the Standard, viam-server runs on the robot's own
computer (an RK3588, `10.0.1.40`), which is also the one that balances the robot, so keep what it is asked
to do small: the front camera is served at half size by default for that reason.

- The robot's `housekeeper` process holds port 8080, which is viam-server's default. Give viam-server
  another: `"network": {"bind_address": "0.0.0.0:8090"}` in the machine's config.
- `run.sh` sources `/opt/ros/humble/setup.bash` and, when it finds no AimDK workspace, the `aimdk_msgs`
  the firmware ships in `/agibot/software/interface`. With those it also adds the firmware's runtime
  libraries (`/agibot/software/aimrte/lib`) and uses the robot's DDS profile
  (`/agibot/software/entry/cfg/ros_dds_configuration.xml`) unless `FASTRTPS_DEFAULT_PROFILES_FILE` is
  already set. The `d2` component's `ros_graph` command shows what the module found.
- The firmware's `aimdk_msgs` has many more messages and services than AgiBot's developer kit documents.
  The lights, joints, odometry and cameras here use some of them.

The module shares its ROS layer with the X2 models, so the ROS node is still named `viam_agibot_x2`; set
`AIMDK_NODE_NAME` in the module's `env` to rename it.

## Motion modes and safety

The D2 takes walking commands only in a gait (`flat_locomotion`, `crawl_locomotion`, `stair_locomotion`,
`charging_locomotion`). The base fails with a clear message in any other mode unless it has
`auto_mode: true`; switch modes yourself with the `d2` component's `set_mode` command. The robot starts
in `zero_torque`.

Two things matter when it walks:

- **Stopping.** AgiBot does not promise that the robot stops when velocity commands stop arriving. The
  base sends zero velocities when it stops and when it is shut down, but a killed module sends nothing.
- **Control.** AgiBot documents no priority between its remote and a program like this one, so keep the
  remote in hand.

## Example fragment

[`d2_fragment_example.json`](d2_fragment_example.json) configures every D2 Max Standard model:

```
world
└── base            the robot's body, midway between the hips: +Y forward, +X right, +Z up
    ├── leg-front-left  the four legs, each drawn at its joints' angles
    ├── leg-front-right
    ├── leg-rear-left
    ├── leg-rear-right
    ├── lidar           front lidar
    ├── camera-front    front color camera
    ├── tof-left        time-of-flight depth cameras, each looking out and about 30° down
    ├── tof-right
    ├── tof-back
    ├── imu             the torso IMU and the odometry's orientation are in the robot's own axes (+X forward)
    └── odometry
```

A Viam base has +Y forward. The robot's own `base_link` has +X forward and +Y to the left, so every frame
under `base` is the robot's mount turned 90° about Z: a point at (x, y, z) in `base_link` is at
(-y, x, z) under `base`. The legs' kinematics, the IMU and the odometry's orientation are in `base_link`'s
axes, and their frames carry the same turn. The odometry's linear velocity is the exception: it is on
the base's axes, +Y forward and +X right, as the base's `SetVelocity` takes it.

The sensor frames are one robot's factory calibration, which each D2 keeps in
`/agibot/data/calibration_results/<serial number>/`. Robots differ by a few millimeters and fractions of
a degree, so replace the values with your own robot's where that matters. Each calibration file holds a
4x4 transform from the sensor to `base_link`, to be turned as above. Do not take the mounts from `/tf_static`: the docking
program publishes those, and they put the camera and the lidar about 140 mm lower than the calibration.

The base's box is the robot's trunk, and each leg is drawn as boxes for its hip, thigh, calf and wheel.
Each camera's frame has a small box and the lidar's a small sphere, so that the 3D scene has a shape to
draw for them. Their sizes are estimates too.
The legs' joints are where the robot's own odometry has them, so the lengths of the legs and the
positions of the wheels are the robot's (see [`d2-leg`](viam_agibot_d2-leg.md)). The trunk's box and
the thickness of the legs' boxes are estimates, from where the sensors sit: AgiBot publishes no
dimensions and the robot carries no meshes, so measure the robot before relying on them to avoid
obstacles. `width_m` is the distance between the left and right wheels.

On the flagship, add a second `d2-lidar` with `"lidar": "rear"` and its own frame.

# Development

```
python3 -m venv .venv && .venv/bin/pip install -r requirements-dev.txt
PATH=.venv/bin:$PATH make test lint
```

The tests run every G2 model against `tests/fake_gdk.py`, an in-memory stand-in shaped like the
documented `agibot_gdk` Python API, and every X2 model against `tests/fake_ros.py`, a fake ROS backend
with a tiny simulated X2. The D2 models run against the same backend with a simulated D2 Max
(`tests/fake_d2.py`).

`make module` builds `dist/archive.tar.gz` for the registry.
