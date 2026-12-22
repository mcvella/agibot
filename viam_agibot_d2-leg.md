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
axle. The joints' positions and axes are those of the robot's own description. Its limits are not: a
sitting robot rests with its knees and hips past them, and the frame system refuses a joint outside its
limits, so the limits here are wider (hip ±45°, thigh ±150°, knee ±172°).

Each link is drawn as a box. The thigh and calf have the description's lengths (296 mm and 300 mm);
their thickness and the hip's and wheel's sizes are estimates, since the robot carries no meshes.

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
