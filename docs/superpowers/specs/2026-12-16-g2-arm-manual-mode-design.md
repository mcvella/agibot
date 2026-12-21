# G2 arms: manual (freedrive) mode

## Goal

`SetManualMode` / `GetManualMode` / `GetProperties.support_manual_mode` on `viam:agibot:g2-left-arm` and
`viam:agibot:g2-right-arm`, so a person can push an arm by hand and it stays where they leave it.
The head and body keep `support_manual_mode=False`.

## What the GDK offers (read from G2-Genie's installed GDK, Dec 2026)

- `Robot.set_control_mode(n)`: 1 joint position, 2 Cartesian impedance, 3 joint impedance. AgiBot lists
  joint impedance for drag teaching (拖拽示教). The mode is **robot-wide**: `target` is fixed at 0.
- `Robot.set_joint_impedance(impedances, control_group)`: group 0 left, 1 right, 2 both; 7 `Impedance`
  per arm; only `kp` is used. Recommended kp range per arm: low (50, 50, 50, 60, 30, 30, 30), high
  (500, 500, 500, 600, 300, 300, 300) N·m/rad. Must be in mode 3 first.
- `Robot.get_joint_impedance()`: 14 `Impedance` (left then right). G2-Genie reports (400, 400, 400, 500,
  200, 200, 200) per arm.
- `Robot.get_motion_control_status().control_mode`: the current mode.
- Mode, impedance, payload and collision detection all reset on reboot.
- Collision detection (off on G2-Genie) drops the robot to mode 1 when an external force crosses its
  threshold, then restores the previous mode after a timeout.
- Head and waist accept mode 3 but have no stiffness setter, so they can't be made compliant.

## Design

All in `G2JointGroup` (`src/agibot_g2/arm.py`).

- `MANUAL_GROUP: ClassVar[Optional[int]]`: 0 on `G2LeftArm`, 1 on `G2RightArm`, `None` otherwise.
- Module-level state shared by both arms: the set of manual groups and an `asyncio.Lock`. The robot
  enters mode 3 when the set becomes non-empty and returns to mode 1 when it empties.
- Config: optional `manual_mode_kp`, a list of 7 positive numbers. Default: the GDK's low end,
  (50, 50, 50, 60, 30, 30, 30).

### `get_properties`

`support_manual_mode = MANUAL_GROUP is not None and not read_only`.

### `set_manual_mode(True)`

1. Refuse on head/body (`NotSupportedError`) or `read_only` (`PermissionError`). Already on: no-op.
2. Interrupt any move (bump `_move_id`, as `stop` does).
3. Under the shared lock: if no arm is manual, `set_control_mode(3)`. Save this arm's 7 kp from
   `get_joint_impedance()`, then `set_joint_impedance(manual_mode_kp, MANUAL_GROUP)`. Add the group.
   If a step fails, undo what was done and re-raise.
4. Start the follow task.

### `set_manual_mode(False)`

1. Cancel the follow task. Already off: no-op.
2. Hold the arm where it is (one joint request at the measured position, zero velocity).
3. Under the shared lock: restore the saved kp, remove the group, and if it was the last one,
   `set_control_mode(1)`.

### `get_manual_mode`

True when this arm's group is in the set and `control_mode == 3`. If the controller has left mode 3
(collision trip, reboot), clean up as `set_manual_mode(False)` would, minus the mode switch, and
return False.

### Follow task

The arm's target streams on `servo.LOOP` (`Robot.joint_servo_control` at 100 Hz) from just before
the mode switch until just after leaving manual mode. Every `MANUAL_FOLLOW_PERIOD_S` (20 ms) the task
reads this arm's joints. At rest the target stays until they are more than `MANUAL_FOLLOW_DEADBAND_RAD`
(2°) from it; then the target follows the joints every period until they have moved slower than
`MANUAL_STILL_RAD_S` (5°/s) for `MANUAL_SETTLE_S` (0.5 s). This keeps the impedance spring from
pulling the arm back without the sawtooth a deadband alone gives. A stream error is logged and ends
manual mode for that arm. Manual mode needs `servo.supported()`; without it the arms report it
unsupported.

Revised after the first on-robot check: the original loop sent the measured position through
`_send` (`joint_control_request`), which plans from where the joints are and so refused every target
with "filter positions size must be larger than 1". Servo control takes a position directly. The
deadband went from 0.5° to 2° because the left arm sagged about 0.6° under gravity at the default
manual stiffness; a deadband below the sag would follow it and let the arm creep down.

Revised after the second on-robot check: lone servo targets sent only when the arm moved made pushing
it jerky (the spring built up for 2°, then let go), and when manual mode ended the arm slid back
part of the way toward its pre-manual pose: with no stream running, the controller fell back to an
older target (our best reading; the next check confirms it). The target now streams continuously, and the follow has two stages.

### Other methods

- `move_to_joint_positions`, `move_through_joint_positions`, `move_through_joint_positions_streamed`:
  raise `RuntimeError("... is in manual mode; call set_manual_mode(false) first")`.
- `stop`: leaves manual mode alone.
- `close`: leaves manual mode, so a reconfigure or shutdown never leaves an arm compliant.
- Joint positions and end pose keep working, which is how taught poses are recorded.

## Docs

`viam_agibot_g2-arm.md` gets a manual mode section: arms only, `manual_mode_kp`, robot-wide mode (the
other arm, head and waist go to mode 3 at their current stiffness), keep collision detection off, set a
payload for tools.

## Tests (fake GDK)

The fake grows `set_joint_impedance`, `get_joint_impedance` and `control_mode` in its status. One test
per behaviour:

- left arm: properties say supported; enable → mode 3 and kp set for group 0; follow loop sends the
  measured joints; moves refused; disable → kp restored, mode 1.
- head and body refuse, and report unsupported.
- both arms: mode 1 only after the second disable.
- controller drops to mode 1 → `get_manual_mode` is False and the loop stops.

## On-robot check (moves hardware, ask first)

Enable on G2-Genie's left arm, push it, confirm it stays put; disable, confirm kp and mode are back to
(400, 400, 400, 500, 200, 200, 200) and 1. If the arm holds still without the loop, the loop can go.
