# Models viam:agibot:x2-left-arm, x2-right-arm, x2-head, x2-waist, x2-left-leg and x2-right-leg

Viam `arm` components for the X2's joint groups. They read joint states from
`/aima/hal/joint/<arm|head|waist|leg>/state`.

| Model          | Joints | Kinematic chain | Moves |
|----------------|--------|-----------------|-------|
| `x2-left-arm`  | `left_shoulder_pitch_joint` … `left_wrist_roll_joint` (7) | `torso_link` → `left_wrist_roll_link` | in `UPPERBODY_REMOTE_SPLIT` |
| `x2-right-arm` | `right_shoulder_pitch_joint` … `right_wrist_roll_joint` (7) | `torso_link` → `right_wrist_roll_link` | in `UPPERBODY_REMOTE_SPLIT` |
| `x2-head`      | `head_yaw_joint`, and `head_pitch_joint` on the X2 Ultra -N | `torso_link` → `head_pitch_link` (cameras mount here) | in `HEAD_ONLY` |
| `x2-waist`     | `waist_yaw_joint`, `waist_pitch_joint`, `waist_roll_joint` | `pelvis` → `torso_link` | no (state and frames only) |
| `x2-left-leg`, `x2-right-leg` | hip pitch, roll, yaw, knee, ankle pitch, roll (6) | `pelvis` → `<side>_ankle_roll_link` | no |

The waist and legs belong to the walking controller, so their models only report state; use them as
frame parents (the arms and head hang off `x2-waist`) and to see the robot's posture.

## Moves

The arms and head move through the AimDK upper body command (`/mc/upper_body_command`), which carries
both arms, the head and both hands in one message. The module streams it at 50 Hz once any of these
components has moved: each joint's setpoint walks toward its target at `speed_degs_per_sec`, and joints
nobody commanded hold where they were. `move_to_joint_positions` checks the targets against the URDF
limits, then waits until every joint is within `tolerance_degs`. It fails if the joints stop getting
closer for 3 s (usually the wrong motion mode; see the `x2` component's `status`) or after
`move_timeout_sec`. `stop` holds the current setpoint. The `x2` component's `release` command, or
switching to a mode other than `UPPERBODY_REMOTE_SPLIT`/`HEAD_ONLY` through it, stops the stream.

`move_through_joint_positions` honors `max_vel_degs_per_sec` and `max_vel_degs_per_sec_joints`.
`move_to_position` is not supported directly: use the motion service, which plans with these
kinematics. The waist, arm and head chains carry a collision box per link (the legs none), so plans
keep the arms off the trunk.

## Configuration

```json
{
  "variant": "ultra_n",
  "speed_degs_per_sec": 30
}
```

| Name                 | Type   | Inclusion | Description |
|----------------------|--------|-----------|-------------|
| `variant`            | string | Optional  | `ultra_n` (nameplate ends in "X2 Ultra -N", default), `ultra` (nameplate ends in "X2 Ultra": head yaw only) or `edu` (X2 EDU: no head). Picks the kinematics. |
| `speed_degs_per_sec` | float  | Optional  | Joint speed for moves (default `30`). |
| `tolerance_degs`     | float  | Optional  | How close every joint has to get for a move to finish (default `2`). |
| `move_timeout_sec`   | float  | Optional  | Longest a single move may take (default `30`). |
| `auto_mode`          | bool   | Optional  | Switch the robot to the motion mode a move needs instead of failing (default `false`). |
| `read_only`          | bool   | Optional  | Refuse moves (always true for the waist and legs). |
| `model_path`         | string | Optional  | A URDF to use instead of the embedded chain. Its movable joints must be AimDK joint names of this group. |

## DoCommand

| Command        | Description |
|----------------|-------------|
| `joint_names`  | The joints this component reports. |
| `joint_states` | Position, velocity, effort and error code for those joints. |
