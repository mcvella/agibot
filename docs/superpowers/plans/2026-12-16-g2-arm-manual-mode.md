# G2 Arm Manual (Freedrive) Mode Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `set_manual_mode` / `get_manual_mode` / `support_manual_mode` on the G2 left and right arm components, so a person can push an arm by hand and it stays where they leave it.

**Architecture:** Manual mode puts the robot in the GDK's joint impedance mode (`Robot.set_control_mode(3)`), drops the arm's stiffness with `Robot.set_joint_impedance`, and runs a 10 Hz task that commands the arm's measured position so the impedance spring doesn't pull it back. The control mode is robot-wide, so module-level state tracks which arms are in manual mode; the robot returns to position mode (1) when the last one leaves. Head and body don't support it.

**Tech Stack:** Python 3.10+, asyncio, Viam Python SDK (`viam.components.arm.Arm`), AgiBot GDK (`agibot_gdk`, faked in tests by `tests/fake_gdk.py`), pytest + pytest-asyncio (`asyncio_mode = auto`).

**Spec:** `docs/superpowers/specs/2026-12-16-g2-arm-manual-mode-design.md`

---

## Background for the implementer

- All four G2 joint-group models (`G2LeftArm`, `G2RightArm`, `G2Head`, `G2Body`) share `G2JointGroup` in `src/agibot_g2/arm.py`. Read that whole file first.
- `gdk.call(interface, method, *args)` calls `agibot_gdk.<interface>().<method>(*args)` in a worker thread. `gdk.motion_interface()` returns `"Robot"` on current GDKs. `gdk.sdk()` returns the `agibot_gdk` module (the `fake_gdk` module in tests). `gdk.get(obj, key)` reads a field from a dict or object.
- GDK calls used here (real signatures from the robot):
  - `Robot.set_control_mode(control_mode: int) -> int` (1 position, 3 joint impedance)
  - `Robot.get_joint_impedance() -> list[Impedance]` (14: left arm joints 1..7, then right)
  - `Robot.set_joint_impedance(impedances: list[Impedance], control_group: int) -> int` (group 0 left, 1 right; 7 entries; only `kp` is used; must be in mode 3 or it is refused)
  - `Robot.get_motion_control_status()` has `control_mode` (int)
  - `agibot_gdk.Impedance(kp=...)` constructs one
  - These return 0 on success and raise on failure.
- Tests: `tests/test_models.py`, helpers `make(cls, **attrs)` and `cfg(**attrs)`. The `fake` fixture in `tests/conftest.py` resets `fake_gdk.WORLD` and yields it.
- Run tests with: `PATH=/private/tmp/claude-501/s/444944280397/scratchpad/venv/bin:$PATH make test` (a venv with `requirements-dev.txt` is already there). Lint: `PATH=/private/tmp/claude-501/s/444944280397/scratchpad/venv/bin:$PATH make lint`. Run the suite once before changing anything and note the pass/skip counts (245 passed, 1 or 2 skipped depending on the environment); compare later runs against that.
- Commit messages end with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_012FAJrAt6Kf9bDtedMHk5HW
  ```
- Work on the existing branch `g2-arm-manual-mode`. Don't push.

## Files

- Modify `tests/fake_gdk.py`: `Impedance`, per-joint `kp`, `control_mode` in the fake robot.
- Modify `tests/conftest.py`: reset the arm module's manual-mode state per test.
- Modify `src/agibot_g2/arm.py`: the feature.
- Modify `tests/test_models.py`: tests, in a new `# --- manual mode ---` section right after `test_read_only_body`.
- Modify `viam_agibot_g2-arm.md`: docs.

---

### Task 1: Fake GDK impedance and control mode

**Files:**
- Modify: `tests/fake_gdk.py`

- [ ] **Step 1: Add an `Impedance` class** after the `JointControlReq` class:

```python
class Impedance:
    def __init__(self, kp=0.0, ki=0.0, kv=0.0):
        self.kp = kp
        self.ki = ki
        self.kv = kv
```

- [ ] **Step 2: Add robot state to `World.reset`** (after `self.stuck_joint = None`):

```python
        # Robot-wide motion control mode (1 position, 2 Cartesian impedance, 3 joint impedance) and
        # the arms' joint stiffness, left arm joints 1..7 then right, as G2-Genie reports them.
        self.control_mode = 1
        self.kp = [400.0, 400.0, 400.0, 500.0, 200.0, 200.0, 200.0] * 2
```

- [ ] **Step 3: Make `Robot.set_control_mode` record the mode** (keep the `cleared` entry; `test_g2` checks it):

```python
    def set_control_mode(self, mode):
        WORLD.cleared.append(f"mode{mode}")
        WORLD.control_mode = mode
        return 0
```

- [ ] **Step 4: Add impedance methods to `Robot`** (after `set_control_mode`):

```python
    def get_joint_impedance(self):
        return [Impedance(kp=k, kv=20.0) for k in WORLD.kp]

    def set_joint_impedance(self, impedances, control_group):
        # The real GDK refuses joint impedance parameters outside joint impedance mode.
        if WORLD.control_mode != 3:
            raise RuntimeError("SetJointImpedance failed: not in joint impedance mode")
        start, count = {0: (0, 7), 1: (7, 7), 2: (0, 14)}[control_group]
        if len(impedances) != count:
            raise RuntimeError("SetJointImpedance failed: wrong length")
        WORLD.kp[start : start + count] = [float(i.kp) for i in impedances]
        return 0
```

- [ ] **Step 5: Report `control_mode` in `MotionControl.get_motion_control_status`:**

```python
    def get_motion_control_status(self):
        return SimpleNamespace(
            mode=1,
            control_mode=WORLD.control_mode,
            error_code=0,
            error_msg="",
            frame_names=["arm_l_end_link"],
            collision_pairs_1=[],
            collision_pairs_2=[],
        )
```

- [ ] **Step 6: Run the whole suite.** Expected: same counts as your pre-change run (nothing uses the new pieces yet).

- [ ] **Step 7: Commit** `tests/fake_gdk.py` with message `tests: fake GDK joint impedance and control mode`.

---

### Task 2: Enter and leave manual mode on the arms

**Files:**
- Modify: `src/agibot_g2/arm.py`
- Modify: `tests/conftest.py`
- Test: `tests/test_models.py`

- [ ] **Step 1: Write the failing tests.** Add `from viam.errors import NotSupportedError` to the imports in `tests/test_models.py` (with the other `viam` imports). Then insert after `test_read_only_body`:

```python
# --- manual mode ---

LOW_KP = [50.0, 50.0, 50.0, 60.0, 30.0, 30.0, 30.0]
ROBOT_KP = [400.0, 400.0, 400.0, 500.0, 200.0, 200.0, 200.0]


async def test_arm_manual_mode_follows_and_restores(fake, monkeypatch):
    monkeypatch.setattr(arm, "MANUAL_FOLLOW_PERIOD_S", 0.01)
    a = make(arm.G2LeftArm)
    assert (await a.get_properties()).support_manual_mode
    assert not await a.get_manual_mode()
    await a.set_manual_mode(True)
    assert await a.get_manual_mode()
    assert fake.control_mode == 3
    assert fake.kp == LOW_KP + ROBOT_KP
    # Someone pushes joint 1 and holds it there (a stuck joint ignores commands, like a hand would):
    # the follow task makes the pushed pose the target.
    fake.stuck_joint = fake_gdk.ARM_L[0]
    fake.joints[fake_gdk.ARM_L[0]] = 0.3
    await asyncio.sleep(0.05)
    req = fake.joint_requests[-1]
    assert req.joint_names == fake_gdk.ARM_L
    assert req.joint_positions[0] == pytest.approx(0.3)
    assert req.joint_velocities == [0.0] * 7
    with pytest.raises(RuntimeError, match="manual mode"):
        await a.move_to_joint_positions(JointPositions(values=[0] * 7))
    await a.stop()  # stop is not a way out of manual mode
    assert await a.get_manual_mode()
    await a.set_manual_mode(False)
    assert not await a.get_manual_mode()
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    sent = len(fake.joint_requests)
    await asyncio.sleep(0.05)
    assert len(fake.joint_requests) == sent  # the follow task is gone
    assert fake.joints[fake_gdk.ARM_L[0]] == pytest.approx(0.3)  # held where it was left


async def test_arm_manual_mode_kp_setting(fake):
    a = make(arm.G2RightArm, manual_mode_kp=[100] * 7)
    await a.set_manual_mode(True)
    assert fake.kp == ROBOT_KP + [100.0] * 7
    await a.set_manual_mode(False)
    for bad in ([100] * 6, [100] * 6 + [0], "soft"):
        with pytest.raises(ValueError, match="manual_mode_kp"):
            arm.G2RightArm.validate_config(cfg(manual_mode_kp=bad))


@pytest.mark.parametrize("cls", [arm.G2Head, arm.G2Body])
async def test_head_and_body_have_no_manual_mode(fake, cls):
    m = make(cls)
    assert not (await m.get_properties()).support_manual_mode
    with pytest.raises(NotSupportedError):
        await m.set_manual_mode(True)
    await m.set_manual_mode(False)  # nothing to leave
    assert not await m.get_manual_mode()
    assert fake.cleared == []


async def test_read_only_arm_has_no_manual_mode(fake):
    a = make(arm.G2LeftArm, read_only=True)
    assert not (await a.get_properties()).support_manual_mode
    with pytest.raises(PermissionError):
        await a.set_manual_mode(True)


async def test_position_mode_returns_after_last_arm_leaves_manual(fake):
    left, right = make(arm.G2LeftArm), make(arm.G2RightArm)
    await left.set_manual_mode(True)
    await left.set_manual_mode(True)  # already on: nothing more happens
    await right.set_manual_mode(True)
    assert fake.kp == LOW_KP * 2
    await left.set_manual_mode(False)
    assert fake.control_mode == 3
    assert fake.kp == ROBOT_KP + LOW_KP
    await right.set_manual_mode(False)
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    assert fake.cleared == ["mode3", "mode1"]
```

- [ ] **Step 2: Run the new tests to see them fail.**
Run: `PATH=/private/tmp/claude-501/s/444944280397/scratchpad/venv/bin:$PATH PYTHONPATH=src python3 -m pytest -q tests/test_models.py -k "manual"`
Expected: FAIL (`set_manual_mode` raises `NotImplementedError`, `MANUAL_FOLLOW_PERIOD_S` missing).

- [ ] **Step 3: Add module-level state to `src/agibot_g2/arm.py`.** After the `STREAM_START_TOLERANCE_DEGS` constant:

```python
# Manual (freedrive) mode: joint impedance mode with low arm stiffness, and a task that commands the
# arm's measured position every MANUAL_FOLLOW_PERIOD_S so the impedance spring doesn't pull it back.
# The GDK's lowest recommended joint stiffness (N·m/rad), joints 1..7.
DEFAULT_MANUAL_KP = (50.0, 50.0, 50.0, 60.0, 30.0, 30.0, 30.0)
MANUAL_FOLLOW_PERIOD_S = 0.1
POSITION_MODE = 1
JOINT_IMPEDANCE_MODE = 3
# The control mode is robot-wide: the arms in manual mode (GDK control group -> the stiffness to
# restore when it leaves), guarded by one lock so the mode switches in order.
_manual_groups: Dict[int, List[float]] = {}
_manual_lock = asyncio.Lock()


def reset_for_tests() -> None:
    global _manual_lock
    _manual_groups.clear()
    _manual_lock = asyncio.Lock()


async def _robot_call(method: str, *args: Any) -> Any:
    result = await gdk.call(gdk.motion_interface(), method, *args)
    if isinstance(result, int) and result != 0:
        raise RuntimeError(f"{method} failed ({result})")
    return result
```

- [ ] **Step 4: Reset that state in `tests/conftest.py`.** In the `fake` fixture, change the import line and add the reset:

```python
    from agibot_g2 import arm, base, gripper

    gripper._last_command.clear()
    base.reset_for_tests()
    arm.reset_for_tests()
```

- [ ] **Step 5: Class attribute, config and init.** In `G2JointGroup`:

Add the class attribute under `READ_ONLY_DEFAULT`:
```python
    # GDK joint impedance control group (0 left arm, 1 right arm); None: no manual mode.
    MANUAL_GROUP: ClassVar[Optional[int]] = None
```

In `__init__`, after `self._move_lock = asyncio.Lock()`:
```python
        self.manual_kp: List[float] = list(DEFAULT_MANUAL_KP)
        self._manual_task: Optional[asyncio.Task] = None
```

In `validate_config`, before `return [], []`:
```python
        if "manual_mode_kp" in attrs:
            kp = attrs["manual_mode_kp"]
            if (
                not isinstance(kp, list)
                or len(kp) != len(DEFAULT_MANUAL_KP)
                or not all(isinstance(k, (int, float)) and k > 0 for k in kp)
            ):
                raise ValueError(f"manual_mode_kp must be a list of {len(DEFAULT_MANUAL_KP)} positive numbers")
```

In `reconfigure`, after the `read_only` line:
```python
        self.manual_kp = [float(k) for k in attrs.get("manual_mode_kp") or DEFAULT_MANUAL_KP]
```

Set the groups on the subclasses:
```python
class G2LeftArm(G2JointGroup):
    MODEL = "viam:agibot:g2-left-arm"
    KINEMATICS = "g2_left_arm.urdf"
    MANUAL_GROUP = 0


class G2RightArm(G2JointGroup):
    MODEL = "viam:agibot:g2-right-arm"
    KINEMATICS = "g2_right_arm.urdf"
    MANUAL_GROUP = 1
```

- [ ] **Step 6: Replace `get_properties`, `set_manual_mode` and `get_manual_mode`** (currently `arm.py:218-225`) with:

```python
    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Arm.Properties:
        return Arm.Properties(
            support_manual_mode=self.MANUAL_GROUP is not None and not self.read_only,
            support_cartesian_commands=False,
        )

    def _in_manual(self) -> bool:
        return self.MANUAL_GROUP is not None and self.MANUAL_GROUP in _manual_groups

    async def set_manual_mode(self, enabled: bool, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        """Freedrive: joint impedance mode, low stiffness, and the arm's own position as its target."""
        if not enabled:
            await self._leave_manual()
            return
        group = self.MANUAL_GROUP
        if group is None:
            raise NotSupportedError(f"{self.name}: the G2's GDK can only make the arms compliant")
        if self.read_only:
            raise PermissionError(f"{self.name} is read_only")
        if group in _manual_groups:
            return
        # End any move: it sees the new move id at its next step and gives up the move lock.
        self._move_id += 1
        self._moving = False
        async with self._move_lock, _manual_lock:
            if group in _manual_groups:  # an overlapping enable got here first
                return
            n = len(DEFAULT_MANUAL_KP)
            saved = [float(gdk.get(i, "kp")) for i in (await _robot_call("get_joint_impedance"))[group * n : (group + 1) * n]]
            first = not _manual_groups
            if first:
                await _robot_call("set_control_mode", JOINT_IMPEDANCE_MODE)
            try:
                await _robot_call("set_joint_impedance", [gdk.sdk().Impedance(kp=k) for k in self.manual_kp], group)
            except Exception:
                if first:
                    try:
                        await _robot_call("set_control_mode", POSITION_MODE)
                    except Exception as e:  # noqa: BLE001 - the first error is the one to report
                        LOGGER.warning("%s: could not return to position mode: %s", self.name, e)
                raise
            _manual_groups[group] = saved
            self._manual_task = asyncio.create_task(self._follow_manual())

    async def get_manual_mode(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        return self._in_manual()

    async def _follow_manual(self) -> None:
        """Command the measured position, so the arm stays wherever it is pushed."""
        zeros = [0.0] * len(self.joint_names)
        try:
            while True:
                await self._send(await self._positions_rad(), zeros)
                await asyncio.sleep(MANUAL_FOLLOW_PERIOD_S)
        except asyncio.CancelledError:
            raise
        except Exception as e:  # noqa: BLE001 - logged; the arm leaves manual mode
            LOGGER.warning("%s: manual mode follow failed, leaving manual mode: %s", self.name, e)
            try:
                await self._leave_manual()
            except Exception as e2:  # noqa: BLE001
                LOGGER.warning("%s: %s", self.name, e2)

    async def _leave_manual(self) -> None:
        """Hold where the arm is, restore its stiffness, and return to position mode if it was the last arm."""
        task, self._manual_task = self._manual_task, None
        if task is not None and task is not asyncio.current_task():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        async with _manual_lock:
            saved = _manual_groups.pop(self.MANUAL_GROUP, None) if self.MANUAL_GROUP is not None else None
            if saved is None:
                return
            steps = [
                ("hold", lambda: self._hold()),
                ("restore stiffness", lambda: _robot_call("set_joint_impedance", [gdk.sdk().Impedance(kp=k) for k in saved], self.MANUAL_GROUP)),
            ]
            if not _manual_groups:
                steps.append(("position mode", lambda: _robot_call("set_control_mode", POSITION_MODE)))
            errors = []
            for what, step in steps:
                try:
                    await step()
                except Exception as e:  # noqa: BLE001 - every step runs; errors are reported together
                    errors.append(f"{what}: {e}")
            if errors:
                raise RuntimeError(f"{self.name} left manual mode with errors: " + "; ".join(errors))

    async def _hold(self) -> None:
        await self._send(await self._positions_rad(), [0.0] * len(self.joint_names))
```

Note the restore runs before the switch to position mode because the GDK refuses `set_joint_impedance` outside mode 3.

- [ ] **Step 7: Refuse moves in manual mode.** In `_move_to`, right after the `read_only` check:

```python
        if self._in_manual():
            raise RuntimeError(f"{self.name} is in manual mode; call set_manual_mode(false) first")
```

In `move_through_joint_positions_streamed`, right after its `read_only` check, add the same two lines.

- [ ] **Step 8: Run the manual-mode tests.**
Run: `PATH=/private/tmp/claude-501/s/444944280397/scratchpad/venv/bin:$PATH PYTHONPATH=src python3 -m pytest -q tests/test_models.py -k "manual"`
Expected: 6 passed (the parametrized head/body test counts twice).

- [ ] **Step 9: Run the full suite and lint.** `make lint test` with the venv on `PATH`. Expected: all pass, lint clean. Fix formatting with `ruff format src tests` if `ruff format --check` complains.

- [ ] **Step 10: Commit** `src/agibot_g2/arm.py tests/conftest.py tests/test_models.py` with message `g2 arms: manual (freedrive) mode through joint impedance`.

---

### Task 3: Leave manual mode when the controller does, and on close

**Files:**
- Modify: `src/agibot_g2/arm.py`
- Test: `tests/test_models.py`

- [ ] **Step 1: Write the failing tests** (append to the manual mode section):

```python
async def test_manual_mode_ends_when_controller_leaves_impedance(fake):
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    fake.control_mode = 1  # e.g. collision detection tripped it back to position control
    assert not await a.get_manual_mode()
    assert a._manual_task is None
    assert fake.cleared == ["mode3"]  # the controller chose the mode; we don't switch it again
    await a.move_to_joint_positions(JointPositions(values=[0] * 7))  # moves work again


async def test_close_leaves_manual_mode(fake):
    a = make(arm.G2LeftArm)
    await a.set_manual_mode(True)
    await a.close()
    assert fake.control_mode == 1
    assert fake.kp == ROBOT_KP * 2
    await a.close()  # idempotent


async def test_manual_mode_enable_failure_returns_to_position_mode(fake, monkeypatch):
    def refuse(self, impedances, control_group):
        raise RuntimeError("SetJointImpedance failed")

    monkeypatch.setattr(fake_gdk.Robot, "set_joint_impedance", refuse)
    a = make(arm.G2LeftArm)
    with pytest.raises(RuntimeError, match="SetJointImpedance"):
        await a.set_manual_mode(True)
    assert fake.control_mode == 1
    assert not await a.get_manual_mode()
```

- [ ] **Step 2: Run them to see the first two fail.**
Run: `... pytest -q tests/test_models.py -k "controller_leaves or close_leaves or enable_failure"`
Expected: `test_manual_mode_ends_when_controller_leaves_impedance` and `test_close_leaves_manual_mode` FAIL; `test_manual_mode_enable_failure_returns_to_position_mode` already passes (Task 2 handles it).

- [ ] **Step 3: Let `_leave_manual` skip the steps the controller has already undone.** Change its signature and steps:

```python
    async def _leave_manual(self, *, controller_left: bool = False) -> None:
        """Hold where the arm is, restore its stiffness, and return to position mode if it was the last arm.

        controller_left: the controller already left joint impedance mode on its own, so only try to
        restore the stiffness (it may refuse outside mode 3) and log instead of raising.
        """
```

and replace the `steps = [...]` block through the end of the method with:

```python
            steps = []
            if not controller_left:
                steps.append(("hold", lambda: self._hold()))
            steps.append(
                ("restore stiffness", lambda: _robot_call("set_joint_impedance", [gdk.sdk().Impedance(kp=k) for k in saved], self.MANUAL_GROUP))
            )
            if not controller_left and not _manual_groups:
                steps.append(("position mode", lambda: _robot_call("set_control_mode", POSITION_MODE)))
            errors = []
            for what, step in steps:
                try:
                    await step()
                except Exception as e:  # noqa: BLE001 - every step runs; errors are reported together
                    errors.append(f"{what}: {e}")
            if errors:
                msg = f"{self.name} left manual mode with errors: " + "; ".join(errors)
                if controller_left:
                    LOGGER.warning(msg)
                else:
                    raise RuntimeError(msg)
```

- [ ] **Step 4: Check the controller's mode in `get_manual_mode`:**

```python
    async def get_manual_mode(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        if not self._in_manual():
            return False
        mode = gdk.get(await _robot_call("get_motion_control_status"), "control_mode")
        if mode is not None and int(mode) != JOINT_IMPEDANCE_MODE:
            LOGGER.warning("%s: the controller left joint impedance mode (now %s); manual mode is off", self.name, mode)
            await self._leave_manual(controller_left=True)
            return False
        return True
```

- [ ] **Step 5: Add `close`** to `G2JointGroup` (after `stop`):

```python
    async def close(self):
        # Never leave an arm compliant after a reconfigure or shutdown.
        try:
            await self._leave_manual()
        except Exception as e:  # noqa: BLE001
            LOGGER.warning("%s: %s", self.name, e)
```

- [ ] **Step 6: Run the manual-mode tests, then the full suite and lint.** Expected: 9 manual tests pass; full suite and `make lint` clean.

- [ ] **Step 7: Commit** `src/agibot_g2/arm.py tests/test_models.py` with message `g2 arms: leave manual mode when the controller does, and on close`.

---

### Task 4: Docs

**Files:**
- Modify: `viam_agibot_g2-arm.md`

- [ ] **Step 1: Add a section** after the `## Moves` section (before `## Configuration`):

```markdown
## Manual mode (freedrive)

The two arms support `set_manual_mode` / `get_manual_mode`, so you can move an arm by hand, for
example to teach poses (read them with `get_joint_positions` or `get_end_position`). The head and
body don't: the GDK has no way to make them compliant, and a compliant waist would drop the torso.

Turning it on switches the robot to joint impedance mode (`Robot.set_control_mode(3)`), sets the
arm's stiffness to `manual_mode_kp` with `Robot.set_joint_impedance`, and every 100 ms commands the
arm's measured position, so it stays where you leave it. Moves are refused until you turn it off;
`stop` doesn't turn it off. Turning it off holds the arm where it is, restores the stiffness it had,
and switches back to position mode (1) once neither arm is in manual mode. Closing the component
(a reconfigure or shutdown) turns it off too.

- The control mode is robot-wide. While either arm is in manual mode, the other arm, the head and
  the waist are in joint impedance mode too, at their own stiffness; they still take moves.
- Keep collision detection off (`Robot.set_collision_detection_config`). When on, pushing the arm
  trips it back to position mode; `get_manual_mode` then reports `false` and cleans up. The
  controller can't take the arm's normal stiffness back outside joint impedance mode, so when it
  later restores mode 3 on its own, the arm stays soft until the next reboot or manual mode cycle.
- Set the payload of a gripper or tool (`Robot.set_payload`), or the arm drifts in impedance mode.
- Mode, stiffness, payload and collision settings reset when the robot reboots.
```

- [ ] **Step 2: Add the attribute** to the Configuration table, after `read_only`:

```markdown
| `manual_mode_kp`     | float[7] | Optional  | Arm joint stiffness (N·m/rad, joints 1–7) in manual mode. Default `[50, 50, 50, 60, 30, 30, 30]`, the GDK's recommended minimum; its maximum is `[500, 500, 500, 600, 300, 300, 300]`. Lower is easier to move; below the recommended range it may oscillate. Arms only. |
```

- [ ] **Step 3: Commit** `viam_agibot_g2-arm.md` with message `docs: g2 arm manual mode`.

---

## After the tasks (controller, not a subagent)

On-robot check on G2-Genie, only with the user's go-ahead, because it moves hardware: deploy the branch, `set_manual_mode(true)` on the left arm, the user pushes it, confirm it stays put; `set_manual_mode(false)`; confirm `get_joint_impedance` is back to (400, 400, 400, 500, 200, 200, 200) and `control_mode` is 1.
