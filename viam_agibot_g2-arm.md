# Models viam:agibot:g2-left-arm, g2-right-arm, g2-head and g2-body

Viam `arm` components for the G2's joint groups. They read joint states from
`Robot.get_joint_states` (`RobotBody.get_state("body_joint_states")` on older GDKs) and move with `Robot.joint_control_request`; streamed moves use `Robot.joint_servo_control`.

| Model         | Joints | Kinematic chain |
|---------------|--------|-----------------|
| `g2-left-arm` | `idx21_arm_l_joint1` … `idx27_arm_l_joint7` | `arm_base_link` → `arm_l_end_link` (flange) |
| `g2-right-arm`| `idx61_arm_r_joint1` … `idx67_arm_r_joint7` | `arm_base_link` → `arm_r_end_link` |
| `g2-head`     | `idx11_head_joint1` … `idx13_head_joint3` (yaw, pitch, roll) | `body_link5` → `head_link3` |
| `g2-body`     | `idx01_body_joint1` … `idx05_body_joint5` (legs and waist) | `base_link` → `arm_base_link` |

Joint names are from Genie Sim's G2 description. If your robot reports different names, set
`joint_names`; the `g2` component's `joint_states` command lists what the robot reports.

## Moves

`move_to_joint_positions` checks the targets against the URDF limits, then sends the target every
200 ms (each command lives 1 s) until every joint is within `tolerance_degs`. It fails if the joints
stop getting closer for 3 s, for example when the motion controller isn't in a mode that takes joint
commands (see the `g2` component's `status`), or after `move_timeout_sec`.

`move_through_joint_positions` does the same for each waypoint and honors `max_vel_degs_per_sec`
and `max_vel_degs_per_sec_joints` in the move options. `stop` holds the current pose.

`move_through_joint_positions_streamed` follows a timed trajectory (the motion service's plans, or
any client's) as its batches arrive. It servoes the joints along the trajectory with
`Robot.joint_servo_control` at the GDK's 100 Hz servo rate, so they don't stop at waypoints;
`joint_control_request` plans each target and blocks until the joints get there, which makes a
stream of targets stutter. Joint groups streaming at the same time (an arm and the body, say) share
one servo request per period. The joints must start within 3° of the first point, and the move fails
if they fall more than 10° behind the trajectory. It ends once the last point's time has passed and
the joints are within tolerance of it. `stop`, or a failure, ends the servo stream where the joints
are. All four models (both arms, head and body) support it on GDKs with `joint_servo_control`.

The kinematics are served both as the URDF and as a typed kinematic model
(`src/agibot_g2/models/*.json`, made from the URDFs by `tools/urdf_to_model`). The typed model gives
every joint `speed_degs_per_sec` as its maximum velocity and 60°/s² as its maximum acceleration,
so planners that time a path (like the motion service when it streams) move at that speed. A custom
`model_path` is served as a URDF only, without speed limits.

`move_to_position` is not supported directly: use the motion service, which plans with these
models' kinematics and moves them joint by joint. The GDK's own `EndEffectorPoseControl` has no
collision checking.

## Configuration

```json
{
  "speed_degs_per_sec": 20
}
```

| Name                 | Type     | Inclusion | Description |
|----------------------|----------|-----------|-------------|
| `speed_degs_per_sec` | float    | Optional  | Joint speed for moves (default `20`). |
| `tolerance_degs`     | float    | Optional  | How close every joint has to get for a move to finish (default `1`). |
| `move_timeout_sec`   | float    | Optional  | Longest a single move may take (default `30`). |
| `read_only`          | bool     | Optional  | Refuse moves; only report state and kinematics (default `false`). |
| `joint_names`        | string[] | Optional  | Robot joint names, in chain order, if they differ from the defaults. |
| `model_path`         | string   | Optional  | A URDF to use instead of the embedded chain. Its movable joints must match `joint_names` in count and order. |

## DoCommand

| Command        | Description |
|----------------|-------------|
| `joint_names`  | The robot joint names this component controls. |
| `joint_states` | Position, velocity and effort for those joints. |
