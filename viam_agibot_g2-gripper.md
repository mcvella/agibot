# Models viam:agibot:g2-left-gripper and g2-right-gripper

Viam `gripper` components for the G2's end effectors. Position is commanded from 0.0 (open) to 1.0
(closed).

On current GDKs the gripper moves through `Robot.move_end_effector_joint`, one joint per hand. For
the omnipicker that joint runs from -0.785 rad (open) to 0 (closed), and 0.0 to 1.0 maps onto it
linearly. Older GDKs use `RobotBody.direct_move("gripper", ...)` with the 0.0 to 1.0 position as
given; `direct_move` takes both sides in one call, so each command includes the other side's last
command (if this module sent one), so moving one gripper doesn't release the other.

`open` and `grab` wait until the position stops changing, up to `settle_sec`. `grab` then returns
whether something is held. That's a guess: closing on nothing also pushes hard (an effort of about
22 on the omnipicker, against about 1 when open), so the gripper is holding something when its
effort is at least `holding_effort` and it stopped more than `closed_tolerance` short of closed.

The two grippers move one after the other: the controller drops one hand's command while the other
hand is moving, so a second move waits for the first to settle.

## Configuration

```json
{
  "open_position": 0.0,
  "closed_position": 1.0
}
```

| Name               | Type  | Inclusion | Description |
|--------------------|-------|-----------|-------------|
| `open_position`    | float | Optional  | Position for `open` (default `0.0`). |
| `closed_position`  | float | Optional  | Position for `grab` (default `1.0`). |
| `velocity`         | float | Optional  | Velocity sent with each command (default `0.2`). |
| `effort`           | float | Optional  | `joint_effort` sent with each command on older GDKs (default `0.0`). |
| `holding_effort`   | float | Optional  | Effort, as the GDK reports it, at or above which `grab` can report holding (default `5`). |
| `closed_tolerance` | float | Optional  | How far short of closed, in joint units (rad on the omnipicker), counts as stopped on something (default `0.03`). |
| `settle_sec`       | float | Optional  | Longest `open` and `grab` wait for the gripper to stop (default `3`). |

## Percent open

`SetPercentOpen` and `GetPercentOpen` are supported: 0.0 is `closed_position` (where `grab` goes) and 1.0 is `open_position` (where `open` goes); `SetPercentOpen` rejects a value outside 0.0..1.0. `SetPercentOpen` waits like `open` and `grab`; a new target or `stop` ends the move in flight.

## DoCommand

| Command        | Arguments  | Description |
|----------------|------------|-------------|
| `set_position` | `position` | Deprecated: use `SetPercentOpen`, whose scale is reversed (0.0 closed, 1.0 open). Move to a position from 0.0 (open) to 1.0 (closed). |
| `state`        |            | The raw end-effector state: joint position (rad on the omnipicker), velocity, effort, current, temperature and errors. |
