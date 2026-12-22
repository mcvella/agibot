# Model viam:agibot:d2-leg

A Viam `arm` for one leg of the D2 Max: its hip, thigh and knee angles and its kinematics, so the frame
system and the 3D scene show the leg where it is. It only reports. The robot's own controller balances
on these joints, so every move command fails, and the module never publishes a joint command.

Joint angles come from `/aima/hal/joint/d2/state`.

## Configuration

```json
{
  "leg": "front_left"
}
```

| Name  | Type   | Inclusion | Description |
|-------|--------|-----------|-------------|
| `leg` | string | Required  | `front_left`, `front_right`, `rear_left` or `rear_right`. |

## Joints

`get_joint_positions` returns three angles in degrees, in this order:

| Joint | Robot's name (front left) | Turns about |
|-------|---------------------------|-------------|
| hip   | `fl_hip_joint`            | the robot's forward axis: swings the leg out to the side |
| thigh | `fl_thigh_joint`          | the robot's sideways axis: swings the thigh forward and back |
| knee  | `fl_knee_joint`           | the robot's sideways axis |

The leg ends in a wheel (`fl_foot_joint`). It is not one of the arm's joints, since a turning wheel looks
the same from any angle; read it with the `joint_states` command.

## Kinematics and frame

`get_kinematics` returns a URDF chain from `base_link`, the middle of the robot's body, to the wheel's
axle. The joints are where the robot's own odometry has them, for the hardware revision its software
calls T3.2:

| From                 | To                   | Forward (mm) | Outward (mm) | Down (mm) |
| -------------------- | -------------------- | ------------ | ------------ | --------- |
| Middle of the body   | Hip axis             | 282          | 80           | 0         |
| Hip axis             | Thigh axis           | 58.5         | 42           | 0         |
| Thigh axis           | Knee axis            | 0            | 45           | 275       |
| Knee axis            | Wheel axle           | 0            | 49.5         | 290       |

"Forward" is toward the front for the front legs and toward the rear for the rear legs. With the legs
straight down, the axles are 681 mm apart front to rear, 433 mm apart left to right, and 565 mm below
the middle of the body. The wheels' radius is 100 mm.

The robot also carries URDFs for two other revisions (T1.1 and T2.2). They are not this robot: T1.1's
legs are 31 mm longer and its wheels 104 mm further apart.

The joint limits are wider than the robot's own (hip ±45°, thigh ±150°, knee ±172°): a sitting robot
rests with its knees and hips just past its limits, and the frame system refuses a joint outside them.

Each link is drawn as a box. The lengths are the ones above; the thickness of the thigh and calf, the
wheel's width and the hip's size are estimates, since the robot carries no meshes.

The chain is in the robot's own axes, with +X forward. A Viam base has +Y forward, so give every leg
this frame, as [`d2_fragment_example.json`](d2_fragment_example.json) does:

```json
{"parent": "base", "orientation": {"type": "ov_degrees", "value": {"x": 0, "y": 0, "z": 1, "th": 90}}}
```

`get_end_position` is the wheel's axle in the robot's own axes.

## DoCommand

| Command        | Returns |
|----------------|---------|
| `joint_names`  | The three joints' names on the robot, and the wheel's. |
| `joint_states` | Position, velocity, effort, temperatures and voltage of the three joints and the wheel. |
