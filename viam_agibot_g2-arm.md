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

## Manual mode (freedrive)

The two arms support `set_manual_mode` / `get_manual_mode`, so you can move an arm by hand, for
example to teach poses (read them with `get_joint_positions` or `get_end_position`). The head and
body don't: the GDK has no way to make them compliant, and a compliant waist would drop the torso.

Turning it on switches the robot to joint impedance mode (`Robot.set_control_mode(3)`) and sets the
arm's stiffness to `manual_mode_kp` with `Robot.set_joint_impedance`, while the arm's target streams
at 100 Hz with `Robot.joint_servo_control`. At rest the target stays put until you push the arm more
than 2° from it; from then on the target follows the arm every 20 ms, so it moves smoothly, until the
arm has been still for half a second. It stays where you leave it, and the 2° deadband, larger than
the arm's sag under gravity at manual stiffness, keeps it from creeping down. Targets are clamped
to the joint limits, so pushing a joint against its end stop is fine. It needs a GDK with
`joint_servo_control`; without one the arms report manual mode unsupported. Moves are refused until
you turn it off; `stop` doesn't turn it off. Turning it off holds the arm where it is, restores the
first stiffness the module saw for that arm since it started, and switches back to position mode (1) once neither arm
is in manual mode. Closing the component (a reconfigure or shutdown) turns it off too.

- The control mode is robot-wide. While either arm is in manual mode, the other arm, the head and
  the waist are in joint impedance mode too, at their own stiffness; they still take moves.
- Keep collision detection off (`Robot.set_collision_detection_config`). When on, pushing the arm
  trips it back to position mode; `get_manual_mode` then reports `false` and cleans up (the cleanup
  happens when `get_manual_mode` is called). When the
  controller leaves joint impedance mode on its own, it can't take the normal stiffness back outside
  mode 3, so the arm stays soft in joint impedance mode until the next manual mode cycle.
- If the module stops without closing (a crash or a kill) while an arm is in manual mode, the robot
  stays in joint impedance mode at manual stiffness. Reboot the robot, or set the control mode back
  to 1, before moving it.
- Set the payload of a gripper or tool (`Robot.set_payload`), or the arm drifts in impedance mode.
- Mode, stiffness, payload and collision settings reset when the robot reboots.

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
| `manual_mode_kp`     | float[7] | Optional  | Arm joint stiffness (N·m/rad, joints 1–7) in manual mode. Default `[50, 50, 50, 60, 30, 30, 30]`, the GDK's recommended minimum; its maximum is `[500, 500, 500, 600, 300, 300, 300]`. Lower is easier to move; below the recommended range it may oscillate. Arms only. |
| `joint_names`        | string[] | Optional  | Robot joint names, in chain order, if they differ from the defaults. |
| `model_path`         | string   | Optional  | A URDF to use instead of the embedded chain. Its movable joints must match `joint_names` in count and order. |

## DoCommand

| Command        | Description |
|----------------|-------------|
| `joint_names`  | The robot joint names this component controls. |
| `joint_states` | Position, velocity and effort for those joints. |
