# G2: move a bin from the floor to a table

## Goal

A client script that makes G2-Genie pick up the clear plastic storage bin on the floor in front of it
and put it on a nearby table: two-handed, holding each short end by the rim. The robot finds the bin
and the table with vision and lines its base up with them. All arm, body and head motion replays
joint poses that were taught once by hand.

## Why this shape

- **No motion planning while holding.** The motion service plans `arm-left` through `body`
  (world → base → body → arm-left), so a planned arm move can also move the waist, and that drags the
  other arm along. Once the bin is held, only `body` and `base` move, so the bin travels rigidly with
  the torso.
- **Taught poses instead of inverse kinematics.** Lining the base up with the bin, to within 2 cm
  and 2°, makes the robot's geometry relative to the bin the same as when it was taught. Replaying
  joint poses then needs no IK and no planner.
- **Later, if lining up isn't accurate enough:** the hand cameras could fine-tune each grasp before
  the grippers close. That is out of scope here.

## Assumptions

- The bin weighs a few kg at most, and pinching its rim with both omnipickers holds it.
- "On the table" means roughly the middle of the near edge, not an exact spot.
- The bin and table are in the room's open floor. The base drives with no lidar avoidance (`base`,
  not `safe-base`) at ≤ 0.1 m/s and ≤ 15°/s, with a person watching.

## Files

- `examples/g2_move_bin.py`: the script. It uses the Viam Python SDK (`viam-sdk`, already in
  `requirements.txt`) and connects with `VIAM_ADDRESS`, `VIAM_API_KEY_ID` and `VIAM_API_KEY`.
- `examples/g2_move_bin.json`: the taught poses and reference relative poses, written by `teach`.
- `tests/test_move_bin.py`: tests of the pure functions.

## Commands

- `teach [--from STEP]`: record poses interactively (see Teaching).
- `run [--from STEP] [--until STEP] [--dry-run]`: run the sequence, or part of it.
- `detect bin|table`: print what vision sees, relative to the robot. Moves nothing.

Component and service names have flags. The defaults are `base`, `body`, `head`, `arm-left`,
`arm-right`, `gripper-left`, `gripper-right` and `sam3-vision`.

## Vision

`sam3-vision` (`viam:sam3-detector:sam3-segments` on `camera-forehead`) takes its prompt at run time
through `{"command": "set_label", "label": ...}` and returns point clouds in the world frame. On this
robot the world frame is the base frame, so the points are relative to the robot. Point clouds are in
meters. The script reads the current label with `{"command": "status"}` and restores it when it
finishes.

- **Bin** (label `plastic storage bin`): take the object with the most points and project its points
  onto the floor plane (x, y).
  - Its **center** is the middle of the minimum-area rectangle, or the middle of the bounding box
    along the principal axes.
  - Its **yaw** is the principal axis of the points' x-y covariance, folded into (−90°, 90°], since
    the bin is symmetric under 180°.
  - The depth camera may miss the transparent walls; the rim and the contents are enough.
- **Table** (label `table`): take the object with the most points. Keep the top surface: points
  within 3 cm of the highest z band that holds at least 30% of the points. From those, the near
  edge is the line fitted to the top points nearest the robot, giving its distance, yaw and top
  height.
- **Known risk:** `sam3-vision` has `depth_threshold_mm: 150`, which may clip a table seen at an
  angle. If it does, add a second sam3 service with the threshold at 0 (a config change, made with
  the user's OK) and pass it with `--table-vision`.

## Lining up

A target pose is `(x, y, yaw)` relative to the robot. `teach` stores the bin's pose at `pregrasp`
and the table edge's pose at `preplace` as the references.

`align(target, reference)`, repeated at most 6 times:
1. Detect the target, with the head in its taught look pose.
2. Compute the error to the reference.
3. If the error is within 2 cm and 2°, stop.
4. Otherwise `spin` by the yaw error, then drive the x and y error with one timed
   `{"command": "velocity", "x_mps", "y_mps"}` on the base (crab drive), at ≤ 0.1 m/s, and stop
   the base.

The tolerances and speeds are flags.

**Getting to the table:** first a coarse move: turn to face the table's center and drive straight
until it is 30 cm farther than the reference distance. Then `align` on the edge.

## Sequence (steps)

```
look_floor   head pose
align_bin    vision + base
crouch       body pose
pregrasp     arm poses
grasp        arm poses
grab         gripper-left.grab(), gripper-right.grab(); both must report holding, else open both,
             replay pregrasp, stand, and exit with an error
lift         body pose
stand        body pose
look_table   head pose
align_table  vision + base (coarse, then align)
preplace     body pose
place        arm poses
release      open both grippers
retreat      arm poses
stand_final  body pose
```

A pose step stores joint positions (degrees) for each component it moves, and the order to move them
in. Each is moved with `move_to_joint_positions`, one component at a time, at the component's
configured `speed_degs_per_sec` (the module ignores `extra`). From `grab` to `release`, no step
moves an arm.

## Teaching

`teach` goes through the pose steps in order. For each one:

- **Arm steps:** turn on manual mode (freedrive) for both arms, let the user move them by hand, press
  Enter to record both, then turn manual mode off.
- **Body and head steps:** a small prompt:
  - `j<N> ±<deg>` nudges one joint
  - `=` keeps the current pose
  - `load <switch>` sets the pose from one of the machine's position-saver switches
  - `ok` records
- **At `pregrasp`:** detect the bin and store its relative pose. At `preplace`, do the same for the
  table edge.
- **`grab` and `release`:** the user can close or open the grippers to check the grip. Nothing is
  recorded for them.

The JSON is written after every step, so `--from` resumes a session.

## Safety and errors

- **Ctrl-C or any exception:** `stop` every arm and the base. The grippers are left as they are, so
  a held bin isn't dropped. If `teach` turned manual mode on, it turns it off on exit.
- **`--dry-run`:** print every move and base command, and send nothing that moves (vision still runs).
- **Alignment:** if it doesn't converge in 6 rounds, stop with the last error shown.

## Tests (no robot)

`tests/test_move_bin.py` checks:

- bin center and yaw from a synthetic point cloud: a rotated box with noise, including yaw near ±90°
- the table near edge and height from a synthetic tabletop with its pedestal
- the alignment error and the commands it produces (spin angle, crab velocities and duration),
  including whether it is within tolerance
- that poses round-trip through the JSON

## On-robot checks (each one moves hardware; ask first)

1. `detect bin`, `detect table`
2. `teach`
3. `run --until align_bin` (base only)
4. `run --until grab`
5. `run --until stand` (bin lifted)
6. full `run`

## Dependency

Teaching uses arm manual mode from `docs/superpowers/specs/2026-12-16-g2-arm-manual-mode-design.md`.
Its on-robot check, which confirms the servo follow loop on the real GDK, must pass
before `teach`.
