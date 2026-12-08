"""AimDK topics, services and helpers shared by the X2 models.

Names and message layouts follow the AimDK X2 interface docs
(https://x2-aimdk.agibot.com/en/latest/Interface/index.html).
"""

import asyncio
import math
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence

from viam.logging import getLogger

from . import ros

LOGGER = getLogger(__name__)

# --- joints ---

_ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll"]
_LEG = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"]

# Joint order of each /aima/hal/joint/<group>/state array: left side first, then right.
GROUP_JOINTS: Dict[str, List[str]] = {
    "arm": [f"left_{j}_joint" for j in _ARM] + [f"right_{j}_joint" for j in _ARM],
    "leg": [f"left_{j}_joint" for j in _LEG] + [f"right_{j}_joint" for j in _LEG],
    "waist": ["waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"],
    "head": ["head_yaw_joint", "head_pitch_joint"],
}
JOINT_GROUP = {name: group for group, names in GROUP_JOINTS.items() for name in names}

JOINT_STATE_TYPE = "aimdk_msgs/msg/JointStateArray"
JOINT_STATE_MAX_AGE = 1.0

DOMAIN_STATES = {1: "damping", 2: "power_down", 3: "disabled", 4: "disconnected"}


def state_topic(group: str) -> str:
    return f"/aima/hal/joint/{group}/state"


def _normalize(name: str) -> str:
    name = name.strip().strip("/")
    return name if name.endswith("_joint") else name + "_joint"


def parse_joint_states(group: str, msg: Any) -> Dict[str, Dict[str, float]]:
    """``{joint name: {position, velocity, effort, error_code}}`` from a JointStateArray.

    Joints are matched by name when the robot's names are the documented ones, and by
    the documented array order otherwise.
    """
    expected = GROUP_JOINTS[group]
    joints = list(getattr(msg, "joints", []) or [])
    names = [_normalize(str(getattr(j, "name", "") or "")) for j in joints]
    by_name = all(n in expected for n in names) and len(set(names)) == len(names)
    out: Dict[str, Dict[str, float]] = {}
    for i, j in enumerate(joints):
        if by_name:
            name = names[i]
        elif i < len(expected):
            name = expected[i]
        else:
            continue
        out[name] = {
            "position": float(getattr(j, "position", 0.0) or 0.0),
            "velocity": float(getattr(j, "velocity", 0.0) or 0.0),
            "effort": float(getattr(j, "effort", 0.0) or 0.0),
            "error_code": int(getattr(j, "error_code", 0) or 0),
        }
    return out


def read_joint_states_sync(groups: Sequence[str], timeout: float = 2.0) -> Dict[str, Dict[str, float]]:
    out: Dict[str, Dict[str, float]] = {}
    for g in groups:
        out.update(parse_joint_states(g, ros.wait_latest(state_topic(g), JOINT_STATE_TYPE, timeout, JOINT_STATE_MAX_AGE)))
    return out


async def read_joint_states(groups: Sequence[str], timeout: float = 2.0) -> Dict[str, Dict[str, float]]:
    out: Dict[str, Dict[str, float]] = {}
    for g in groups:
        msg = await ros.latest(state_topic(g), JOINT_STATE_TYPE, timeout, JOINT_STATE_MAX_AGE)
        out.update(parse_joint_states(g, msg))
    return out


def domain_state(group: str) -> Optional[str]:
    msg = ros.peek(state_topic(group), JOINT_STATE_TYPE, JOINT_STATE_MAX_AGE)
    if msg is None:
        return None
    value = int(getattr(getattr(msg, "state", None), "value", 0) or 0)
    return DOMAIN_STATES.get(value, "ok")


# --- motion control modes ---

MODES = [
    "PASSIVE_DEFAULT",
    "DAMPING_DEFAULT",
    "JOINT_DEFAULT",
    "STAND_DEFAULT",
    "LOCOMOTION_DEFAULT",
    "HEAD_ONLY",
    "UPPERBODY_REMOTE_SPLIT",
]
WALK_MODES = ("STAND_DEFAULT", "LOCOMOTION_DEFAULT")
ARM_MODE = "UPPERBODY_REMOTE_SPLIT"
HEAD_MODE = "HEAD_ONLY"

ACTION_STATUS = {0: "idle", 100: "running", 200: "transition", 300: "uninterruptible_transition"}
SET_ACTION_CODES = {
    2: "InvalidRequest",
    3: "UnknownAction",
    4: "InvalidPosture",
    5: "InRecovery",
    6: "SecureLevelForbid (safety protection, for example after a fall)",
    7: "Starting",
    8: "MovingBusy",
    9: "MotionBusy",
    10: "NoTransitionPath",
    100: "MotionBusy: PositionControlPrepare",
    101: "MotionBusy: ForceControlPrepare",
    102: "MotionBusy: Walking",
    103: "MotionBusy: Offroad",
    104: "MotionBusy: VrTeleop",
    105: "MotionBusy: LieUp",
    106: "MotionBusy: ProneUp",
    107: "MotionBusy: SitDown",
    108: "MotionBusy: SitUp",
    109: "MotionBusy: DataCollection",
    110: "MotionBusy: WholeBodyTeleop",
}
FSM_STATES = {0: "unknown", 1: "starting", 2: "stable", 3: "moving", 4: "safe", 5: "special", 6: "test"}
BODY_POSES = {0: "unknown", 1: "stand", 2: "lie_face_up", 3: "lie_face_down", 4: "sit", 5: "squat", 6: "falling"}
SPEED_MODES = {0: "none", 1: "low", 2: "medium", 3: "high", 4: "step"}

COMMON_STATE_TOPIC = "/aima/mc/common/state"
COMMON_STATE_TYPE = "aimdk_msgs/msg/McCommonState"
SRV_GET_ACTION = ("/aimdk_5Fmsgs/srv/GetMcAction", "aimdk_msgs/srv/GetMcAction")
SRV_SET_ACTION = ("/aimdk_5Fmsgs/srv/SetMcAction", "aimdk_msgs/srv/SetMcAction")
SRV_SET_INPUT = ("/aimdk_5Fmsgs/srv/SetMcInputSource", "aimdk_msgs/srv/SetMcInputSource")
SRV_GET_INPUT = ("/aimdk_5Fmsgs/srv/GetCurrentInputSource", "aimdk_msgs/srv/GetCurrentInputSource")
SRV_PRESET = ("/aimdk_5Fmsgs/srv/SetMcPresetMotion", "aimdk_msgs/srv/SetMcPresetMotion")
SRV_HAND_TYPE = ("/aimdk_5Fmsgs/srv/GetHandType", "aimdk_msgs/srv/GetHandType")
COMMON_SUCCESS = 1  # CommonState.SUCCESS


async def current_mode() -> str:
    """The motion control mode (``action_desc``), from the 10 Hz common state topic or the GetMcAction service."""
    msg = ros.peek(COMMON_STATE_TOPIC, COMMON_STATE_TYPE, max_age=2.0)
    if msg is None:
        try:
            msg = await ros.latest(COMMON_STATE_TOPIC, COMMON_STATE_TYPE, timeout=1.0, max_age=2.0)
        except TimeoutError:
            msg = None
    if msg is not None:
        return str(msg.action_info.action_desc)
    resp = await ros.call(*SRV_GET_ACTION, lambda req: None)
    return str(resp.info.action_desc)


async def set_mode(mode: str) -> None:
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}, got {mode!r}")

    def build(req: Any) -> None:
        req.source = input_source_name()
        req.command.action_desc = mode

    resp = await ros.call(*SRV_SET_ACTION, build)
    code = int(resp.response.header.code)
    status = int(resp.response.status.value)
    if code != 0 or status != COMMON_SUCCESS:
        reason = SET_ACTION_CODES.get(code, f"code {code}")
        raise RuntimeError(f"robot refused mode {mode}: {reason} (status {status})")


async def require_mode(wanted: Sequence[str], auto_mode: bool, what: str) -> None:
    """Fail unless the robot is in one of ``wanted``; with ``auto_mode``, switch to the first one."""
    mode = await current_mode()
    if mode in wanted:
        return
    if not auto_mode:
        raise RuntimeError(
            f"{what} needs motion mode {' or '.join(wanted)}, but the robot is in {mode or 'an unknown mode'}. "
            f'Switch with the x2 component\'s {{"command": "set_mode", "mode": "{wanted[0]}"}}, or set auto_mode.'
        )
    LOGGER.info("switching motion mode from %s to %s for %s", mode, wanted[0], what)
    await set_mode(wanted[0])
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        msg = ros.peek(COMMON_STATE_TOPIC, COMMON_STATE_TYPE, max_age=2.0)
        if msg is None or (str(msg.action_info.action_desc) in wanted and int(msg.action_info.status.value) == 0):
            return
        await _sleep(0.1)
    raise TimeoutError(f"robot did not finish switching to {wanted[0]}")


async def _sleep(s: float) -> None:
    import asyncio

    await asyncio.sleep(s)


# --- input source ---

_input_lock = threading.Lock()
_input_registered = False


def input_source_name() -> str:
    return os.environ.get("AIMDK_INPUT_SOURCE", "sdk_viam")


def input_source_priority() -> int:
    return int(os.environ.get("AIMDK_INPUT_PRIORITY", "40"))


def ensure_input_source_sync() -> None:
    """Register (or re-enable) this module's motion control input source, once per process."""
    global _input_registered
    with _input_lock:
        if _input_registered:
            return

        def attempt(action: int) -> bool:
            def build(req: Any) -> None:
                req.action.value = action
                req.input_source.name = input_source_name()
                req.input_source.priority = input_source_priority()
                req.input_source.timeout = 1000

            try:
                resp = ros.call_sync(*SRV_SET_INPUT, build)
            except TimeoutError as e:
                LOGGER.warning("input source request failed: %s", e)
                return False
            return int(resp.response.header.code) == 0

        # ADD (1001) fails when the source exists already; then MODIFY (1002) so a changed
        # priority or timeout takes effect, and ENABLE (2001) it.
        if not (attempt(1001) or (attempt(1002) and attempt(2001)) or attempt(2001)):
            raise RuntimeError(f"could not register motion control input source {input_source_name()!r}")
        LOGGER.info("registered motion control input source %s", input_source_name())
        _input_registered = True


async def check_control(what: str) -> None:
    """Fail if a higher-priority input source (usually the remote) holds motion control.

    Motion control only acts on commands from the active input source, the live one with the
    highest priority. Without this check, moves from this module would be silently ignored.
    """
    try:
        resp = await ros.call(*SRV_GET_INPUT, lambda req: None, attempts=3)
    except (TimeoutError, AttributeError) as e:
        LOGGER.debug("could not read the current input source: %s", e)
        return
    src = getattr(resp, "input_source", None)
    name = str(getattr(src, "name", "") or "")
    priority = int(getattr(src, "priority", 0) or 0)
    if name and name != input_source_name() and priority > input_source_priority():
        who = "the remote controller" if name == "rc" else f"input source {name!r}"
        raise RuntimeError(
            f"{what}: {who} (priority {priority}) has motion control, so the robot ignores this module "
            f"({input_source_name()!r}, priority {input_source_priority()}). Turn the remote off or disconnect it, "
            "or raise AIMDK_INPUT_PRIORITY in the module's env."
        )


async def ensure_input_source() -> None:
    import asyncio

    await asyncio.to_thread(ensure_input_source_sync)


def reset_for_tests() -> None:
    global _input_registered
    _input_registered = False
    _upper_body.reset()


# --- periodic publishing ---


class Streamer:
    """Calls ``tick`` at ``hz`` in a thread while running. ``tick`` returns False to stop."""

    def __init__(self, name: str, hz: float, tick: Callable[[float], bool]):
        self.name = name
        self.period = 1.0 / hz
        self.tick = tick
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        with self._lock:
            if self.running:
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name=self.name, daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        t = self._thread
        if t is not None and t is not threading.current_thread():
            t.join(timeout=1.0)

    def _run(self) -> None:
        last = time.monotonic()
        nxt = last
        while not self._stop.is_set():
            now = time.monotonic()
            try:
                if not self.tick(now - last):
                    return
            except Exception as e:  # noqa: BLE001 - keep streaming; log once per error
                LOGGER.warning("%s: %s", self.name, e)
            last = now
            nxt += self.period
            delay = nxt - time.monotonic()
            if delay < 0:
                nxt = time.monotonic()
                delay = 0
            self._stop.wait(delay)


# --- upper body command (/mc/upper_body_command) ---

UPPER_BODY_TOPIC = "/mc/upper_body_command"
UPPER_BODY_TYPE = "aimdk_msgs/msg/UpperBodyCommandArray"
HAND_STATE_TOPIC = "/aima/hal/joint/hand/state"
HAND_STATE_TYPE = "aimdk_msgs/msg/HandStateArray"
HAND_CLAW = 1  # UpperBodyCommandArray.HAND_CLAW_OPEN_CLOSE
UPPER_BODY_HZ = 50.0


def claw_state(side: str) -> Optional[Any]:
    """The latest HandState of one claw (``"left"`` or ``"right"``), or None."""
    msg = ros.peek(HAND_STATE_TOPIC, HAND_STATE_TYPE, max_age=2.0)
    if msg is None:
        return None
    hands = list(getattr(msg, f"{side}_hands", []) or [])
    return hands[0] if hands else None


class UpperBody:
    """Streams one UpperBodyCommandArray at 50 Hz for the arms, head and claws together.

    The message carries both arms, the head and both hands, so every component that
    moves one of them goes through here. Each joint's setpoint walks toward its
    target at that joint's speed, so moves are smooth even though the robot gets a
    target at every tick. Joints nobody has commanded hold where they were when
    streaming started.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._streamer = Streamer("aimdk-upper-body", UPPER_BODY_HZ, self._tick)
        self.reset()

    def reset(self) -> None:
        if hasattr(self, "_streamer"):
            self._streamer.stop()
        self.setpoint: Dict[str, float] = {}
        self.target: Dict[str, float] = {}
        self.speed: Dict[str, float] = {}
        self.claw: Dict[str, float] = {}
        self.seq = 0

    @property
    def streaming(self) -> bool:
        return self._streamer.running

    def _seed(self) -> None:
        if all(n in self.setpoint for n in GROUP_JOINTS["arm"] + GROUP_JOINTS["head"]):
            return
        states = read_joint_states_sync(["arm"])
        try:
            states.update(read_joint_states_sync(["head"], timeout=0.5))
        except TimeoutError:
            pass  # X2 EDU has no head
        for name in GROUP_JOINTS["arm"] + GROUP_JOINTS["head"]:
            if name not in self.setpoint:
                pos = states.get(name, {}).get("position", 0.0)
                self.setpoint[name] = pos
                self.target.setdefault(name, pos)

    def command(self, targets: Dict[str, float], speeds: Dict[str, float]) -> None:
        """Set targets (rad) and speeds (rad/s) and make sure streaming is on."""
        with self._lock:
            self._seed()
            self.target.update(targets)
            self.speed.update(speeds)
        self._streamer.start()

    def hold(self, names: Sequence[str]) -> None:
        """Stop the named joints where their setpoints are now."""
        with self._lock:
            for n in names:
                if n in self.setpoint:
                    self.target[n] = self.setpoint[n]

    def set_claw(self, side: str, position: float) -> None:
        with self._lock:
            self._seed()
            self.claw[side] = position
            for other in ("left", "right"):
                if other not in self.claw:
                    s = claw_state(other)
                    self.claw[other] = float(getattr(s, "position", 1.0)) if s is not None else 1.0
        self._streamer.start()

    def settled(self, names: Sequence[str]) -> bool:
        with self._lock:
            return all(abs(self.setpoint.get(n, 0.0) - self.target.get(n, 0.0)) < 1e-6 for n in names)

    def release(self) -> None:
        """Stop streaming; the next command starts again from the measured joint positions."""
        self._streamer.stop()
        with self._lock:
            self.setpoint.clear()
            self.target.clear()
            self.claw.clear()

    def _tick(self, dt: float) -> bool:
        with self._lock:
            dt = min(dt, 0.1)
            for name, target in self.target.items():
                cur = self.setpoint.get(name, target)
                step = self.speed.get(name, math.radians(20)) * dt
                delta = target - cur
                self.setpoint[name] = target if abs(delta) <= step else cur + math.copysign(step, delta)
            msg = ros.new(UPPER_BODY_TYPE)
            # Motion control silently drops upper body commands with an old (or zero) stamp.
            ros.stamp(msg.header)
            msg.header.frame_id = "mc_upper_body"
            msg.header.sequence = self.seq
            self.seq += 1
            msg.source = input_source_name()
            msg.head_pos = [float(self.setpoint.get(n, 0.0)) for n in GROUP_JOINTS["head"]]
            msg.arm_pos = [float(self.setpoint.get(n, 0.0)) for n in GROUP_JOINTS["arm"]]
            if self.claw:
                msg.hand_sub_mode = HAND_CLAW
                msg.hand_pos = [float(self.claw.get("left", 1.0)), float(self.claw.get("right", 1.0))]
            else:
                msg.hand_sub_mode = 0
                msg.hand_pos = []
        ros.publish(UPPER_BODY_TOPIC, UPPER_BODY_TYPE, msg)
        return True


_upper_body = UpperBody()


def upper_body() -> UpperBody:
    return _upper_body


# --- voice agent ---

# AgiBot's voice agent runs on the X2 Ultra's interaction computer (PC3). Its run mode
# (AgentPropertyIdType.msg, AGENT_PROPERTY_RUN_MODE) is one of:
# - no_voice: the agent is off and captures no audio.
# - only_voice: no voice assistant; the agent only provides noise-reduced microphone audio.
# - normal: the voice assistant and speech recognition are on (the factory setting).
# The agent saves the mode in its configuration. The X2 EDU has no voice agent.
SRV_SET_AGENT = ("/aimdk_5Fmsgs/srv/SetAgentPropertiesRequest", "aimdk_msgs/srv/SetAgentPropertiesRequest")
AGENT_PROPERTY_TYPE = "aimdk_msgs/msg/AgentPropertiesValue"
AGENT_PROPERTY_RUN_MODE = 2
AGENT_RUN_MODES = ("no_voice", "only_voice", "normal")


def set_agent_run_mode_sync(mode: str) -> None:
    """Set the voice agent's run mode, raising if the agent doesn't answer or refuses it."""
    if mode not in AGENT_RUN_MODES:
        raise ValueError(f"unknown voice agent run mode {mode!r}; valid: {', '.join(AGENT_RUN_MODES)}")

    def build(req: Any) -> None:
        prop = ros.new(AGENT_PROPERTY_TYPE)
        prop.key.value = AGENT_PROPERTY_RUN_MODE
        prop.value = mode
        req.contents.properties = [prop]

    resp = ros.call_sync(*SRV_SET_AGENT, build)
    code = int(getattr(resp.header.header, "code", 0) or 0)
    status = int(getattr(resp.header.status, "value", 0) or 0)
    if code != 0 or status not in (0, COMMON_SUCCESS):
        message = str(getattr(resp.header, "message", "") or "")
        raise RuntimeError(f"the voice agent refused run mode {mode}: {message or 'no reason given'} (code {code}, status {status})")


async def set_agent_run_mode(mode: str) -> None:
    await asyncio.to_thread(set_agent_run_mode_sync, mode)
