"""AimDK topics, services and helpers shared by the D2 Max models.

The mode services, the velocity topic, the torso IMU, the front lidar and the robot state are in
AgiBot's AimDK for the D2 Max (v0.1.0). The joints, the odometry, the cameras and the lights are not:
their names here were read off a D2 Max Standard running firmware ``test-kt2601-soc0-v0.8-rc10``.
"""

import asyncio
import json
import threading
import time
from typing import Any, Dict, List, Mapping, Optional, Tuple

from viam.logging import getLogger

from agibot_x2 import ros
from agibot_x2.aimdk import input_source_name

LOGGER = getLogger(__name__)

# --- robot state ---

# The control center gathers the mode, the emergency stop, the batteries, docking, Wi-Fi and the
# sensors' frame rates into one JSON snapshot a second.
STATE_TOPIC = "/aima/control_center/robot_state_json"
STATE_TYPE = "std_msgs/msg/String"
STATE_MAX_AGE = 3.0

ESTOP_NONE = "EMERGENCY_STOP_STATE_NONE"
CHARGE_NONE = "CHARGE_INPUT_STATE_NONE"

_state_lock = threading.Lock()
_parsed: Tuple[Optional[str], Dict[str, Any]] = (None, {})


def parse_state(msg: Any) -> Dict[str, Any]:
    """The snapshot in a ``std_msgs/String``. Parsed once for each message, however many components read it."""
    global _parsed
    data = str(getattr(msg, "data", "") or "")
    with _state_lock:
        if data == _parsed[0]:
            return _parsed[1]
    try:
        state = json.loads(data)
    except ValueError as e:
        raise RuntimeError(f"the robot state on {STATE_TOPIC} is not JSON: {e}") from e
    if not isinstance(state, dict):
        raise RuntimeError(f"the robot state on {STATE_TOPIC} is not a JSON object")
    with _state_lock:
        _parsed = (data, state)
    return state


def peek_state(max_age: float = STATE_MAX_AGE) -> Optional[Dict[str, Any]]:
    """The newest snapshot without waiting, or None when there is none that new."""
    msg = ros.peek(STATE_TOPIC, STATE_TYPE, max_age)
    return None if msg is None else parse_state(msg)


async def robot_state(timeout: float = 3.0) -> Dict[str, Any]:
    return parse_state(await ros.latest(STATE_TOPIC, STATE_TYPE, timeout, STATE_MAX_AGE))


def dig(obj: Any, *path: str, default: Any = None) -> Any:
    for key in path:
        if not isinstance(obj, Mapping) or key not in obj:
            return default
        obj = obj[key]
    return obj


_SECRET_PARTS = ("password", "passwd", "psk", "secret", "token", "serial", "mac_address")
_SECRET_KEYS = ("sn", "mac", "bssid", "imei", "imsi", "iccid")


def _private(key: str) -> bool:
    k = key.lower()
    return k in _SECRET_KEYS or k.endswith(("_sn", "_mac")) or any(part in k for part in _SECRET_PARTS)


def scrub(obj: Any) -> Any:
    """``obj`` without what should not leave the robot: the snapshot carries the Wi-Fi password, the serial number and MAC addresses."""
    if isinstance(obj, Mapping):
        return {str(k): scrub(v) for k, v in obj.items() if not _private(str(k))}
    if isinstance(obj, (list, tuple)):
        return [scrub(v) for v in obj]
    return obj


def check_estop(what: str) -> None:
    """Fail when the newest snapshot says an emergency stop is pressed. No snapshot is not a reason to fail."""
    state = peek_state()
    estop = state.get("emergency_stop_state") if state else None
    if estop and estop != ESTOP_NONE:
        raise RuntimeError(f"{what}: the robot's emergency stop is active ({estop})")


# --- motion control modes ---

MODES = [
    "zero_torque",
    "damping",
    "stand",
    "sit",
    "flat_locomotion",
    "crawl_locomotion",
    "stair_locomotion",
    "charging_locomotion",
]
# What AgiBot's example programs, written for earlier firmware, call the gaits.
LEGACY_MODES = ["locomotion", "crouch", "negotiation_locomotion"]
AUTO_WALK_MODE = "flat_locomotion"

ACTION_STATUS = {0: "idle", 100: "running", 200: "transition"}
TRANSITION = 200
COMMON_STATES = {
    0: "unknown",
    1: "success",
    2: "failure",
    3: "aborted",
    4: "timeout",
    5: "invalid",
    6: "in manual",
    100: "not ready",
    200: "pending",
    300: "created",
    400: "running",
}
COMMON_SUCCESS = 1

SRV_GET_ACTION = ("/aimdk_5Fmsgs/srv/GetMcAction", "aimdk_msgs/srv/GetMcAction")
SRV_SET_ACTION = ("/aimdk_5Fmsgs/srv/SetMcAction", "aimdk_msgs/srv/SetMcAction")
SRV_DOCKING = ("/aimdk_5Fmsgs/srv/DockingCommand", "aimdk_msgs/srv/DockingCommand")
# AgiBot's own gateway gives the robot this long to answer a mode switch or a docking request.
SLOW_CALL_S = 20.0
MODE_SWITCH_S = 15.0


def is_walk_mode(mode: str) -> bool:
    """Whether the robot takes velocity commands in ``mode``: the gaits, by either firmware's names."""
    return "locomotion" in mode


async def query_mode() -> Tuple[str, int]:
    """The mode and its status (see ACTION_STATUS) from the GetMcAction service."""
    resp = await ros.call(*SRV_GET_ACTION, lambda req: None, attempts=3, attempt_timeout=1.0)
    return str(resp.info.action_desc), int(resp.info.status.value)


async def current_mode() -> str:
    """The motion control mode: from the state snapshot when there is a new one, else from the service."""
    mode = dig(peek_state(), "mc_robot_status", "mode")
    if mode:
        return str(mode)
    return (await query_mode())[0]


async def _call_once(service: str, type_name: str, build: Any, what: str) -> Any:
    """One request, never sent twice: AgiBot says not to repeat a motion or docking request that got no answer."""
    try:
        return await ros.call(service, type_name, build, attempts=1, attempt_timeout=SLOW_CALL_S)
    except TimeoutError as e:
        if "no answer" in str(e):
            raise TimeoutError(
                f"{what} got no answer in {SLOW_CALL_S:.0f}s. The robot may be doing it anyway: read its mode before asking again"
            ) from e
        raise


async def set_mode(mode: str) -> None:
    if mode not in MODES and mode not in LEGACY_MODES:
        raise ValueError(f"mode must be one of {MODES} (or, on earlier firmware, {LEGACY_MODES}), got {mode!r}")

    def build(req: Any) -> None:
        req.source = input_source_name()
        req.command.action_desc = mode

    resp = await _call_once(*SRV_SET_ACTION, build, f"the switch to {mode}")
    status = int(resp.response.status.value)
    if status != COMMON_SUCCESS:
        code = int(getattr(resp.response.header, "code", 0) or 0)
        message = str(getattr(resp.response, "message", "") or "")
        detail = f": {message}" if message else ""
        raise RuntimeError(f"robot refused mode {mode}: {COMMON_STATES.get(status, status)} (code {code}){detail}")


async def wait_for_mode(mode: str, timeout: float = MODE_SWITCH_S) -> None:
    """Wait until the robot is in ``mode`` and has finished getting there. Being told the switch was accepted is not that."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            now, status = await query_mode()
        except TimeoutError:
            # the snapshot lags by up to a second and has no transition flag, so it is the second choice
            now, status = str(dig(peek_state(), "mc_robot_status", "mode") or ""), 0
        if now == mode and status != TRANSITION:
            return
        await asyncio.sleep(0.2)
    raise TimeoutError(f"robot did not finish switching to {mode} in {timeout:.0f}s")


async def require_walk_mode(auto_mode: bool, what: str) -> None:
    """Fail unless the robot is in a gait; with ``auto_mode``, switch it to flat_locomotion."""
    mode = await current_mode()
    if is_walk_mode(mode):
        return
    if not auto_mode:
        raise RuntimeError(
            f"{what} needs a walking mode such as {AUTO_WALK_MODE}, but the robot is in {mode or 'an unknown mode'}. "
            f'Switch with the d2 component\'s {{"command": "set_mode", "mode": "{AUTO_WALK_MODE}"}}, or set auto_mode.'
        )
    LOGGER.info("switching motion mode from %s to %s for %s", mode, AUTO_WALK_MODE, what)
    await set_mode(AUTO_WALK_MODE)
    await wait_for_mode(AUTO_WALK_MODE)


def resolve_service(default: str, type_name: str) -> str:
    """The name the robot serves ``type_name`` under. AgiBot's guide gives default names and says a robot's may differ."""
    try:
        services = ros.backend().graph()["services"]
    except Exception as e:  # noqa: BLE001 - the default name is still worth trying
        LOGGER.debug("could not list the ROS services: %s", e)
        return default
    if default in services:
        return default
    named = sorted(name for name, types in services.items() if type_name in types)
    return named[0] if named else default


async def start_docking() -> Dict[str, Any]:
    """Ask the robot to walk to its charger and dock. There is no request that cancels it."""
    service = await asyncio.to_thread(resolve_service, *SRV_DOCKING)

    def build(req: Any) -> None:
        req.command = 1

    resp = await _call_once(service, SRV_DOCKING[1], build, "the docking request")
    return {"accepted": bool(resp.accepted), "message": str(getattr(resp, "message", "") or "")}


# --- joints ---

LEGS = ["fl", "fr", "rl", "rr"]
JOINTS: List[str] = [f"{leg}_{part}_joint" for leg in LEGS for part in ("hip", "thigh", "knee", "foot")]
JOINT_STATE_TOPIC = "/aima/hal/joint/d2/state"
JOINT_STATE_TYPE = "aimdk_msgs/msg/JointStateArray"
# The robot also has /aima/hal/joint/d2/command. Nothing here publishes to it: it moves single
# motors under the controller that is balancing the robot.


def _float(obj: Any, name: str) -> float:
    return float(getattr(obj, name, 0.0) or 0.0)


def parse_joint_states(msg: Any) -> Dict[str, Dict[str, float]]:
    out: Dict[str, Dict[str, float]] = {}
    for i, j in enumerate(list(getattr(msg, "joints", []) or [])):
        name = str(getattr(j, "name", "") or "") or (JOINTS[i] if i < len(JOINTS) else f"joint_{i}")
        out[name] = {
            "position": _float(j, "position"),
            "velocity": _float(j, "velocity"),
            "effort": _float(j, "effort"),
            "coil_temperature_c": _float(j, "coil_temp"),
            "motor_temperature_c": _float(j, "motor_temp"),
            "motor_volts": _float(j, "motor_vol"),
        }
    return out


async def read_joint_states(timeout: float = 2.0) -> Dict[str, Dict[str, float]]:
    return parse_joint_states(await ros.latest(JOINT_STATE_TOPIC, JOINT_STATE_TYPE, timeout, max_age=1.0))


# --- lights ---

SRV_GET_LIGHT = ("/aimdk_5Fmsgs/srv/GetLightState", "aimdk_msgs/srv/GetLightState")
SRV_SET_LIGHT = ("/aimdk_5Fmsgs/srv/SetLightState", "aimdk_msgs/srv/SetLightState")
# Component ids: two white lights with a brightness, two colored ones.
LIGHTS = {"illumination_1": 43, "illumination_2": 44, "rgb_1": 45, "rgb_2": 46}
WHITE_LIGHTS = ("illumination_1", "illumination_2")
LIGHT_HZ = 10000


def _light_id(light: Any) -> int:
    if light not in LIGHTS:
        raise ValueError(f"light must be one of {sorted(LIGHTS)}, got {light!r}")
    return LIGHTS[str(light)]


async def get_light(light: str) -> Dict[str, Any]:
    component = _light_id(light)

    def build(req: Any) -> None:
        req.component_id.value = component

    resp = await ros.call(*SRV_GET_LIGHT, build, attempts=3, attempt_timeout=1.0)
    if int(resp.header.status.value) != COMMON_SUCCESS:
        raise RuntimeError(f"robot could not read light {light}: {getattr(resp.header, 'message', '')}")
    return {
        "light": light,
        "brightness_percent": int(resp.brightness_percent),
        "frequency_hz": int(resp.frequency_hz),
        "red": int(resp.red),
        "green": int(resp.green),
        "blue": int(resp.blue),
    }


def _bounded(value: Any, top: int, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 <= value <= top:
        raise ValueError(f"{name} must be a number from 0 to {top}, got {value!r}")
    return int(value)


async def set_light(light: str, command: Mapping[str, Any]) -> Dict[str, Any]:
    """Set a white light's brightness (0 to 100) or a colored light's red, green and blue (0 to 255)."""
    component = _light_id(light)
    keys = ("brightness_percent",) if light in WHITE_LIGHTS else ("red", "green", "blue")
    given = {k: _bounded(command[k], 100 if k == "brightness_percent" else 255, k) for k in keys if k in command}
    if not given:
        raise ValueError(f"light {light} takes {' and '.join(keys)}")
    # the request carries every field, so what is not being changed has to be sent back as it is
    values = await get_light(light)
    values.update(given)

    def build(req: Any) -> None:
        req.component_id.value = component
        req.frequency_hz = values["frequency_hz"] or LIGHT_HZ
        req.brightness_percent = values["brightness_percent"]
        req.red, req.green, req.blue = values["red"], values["green"], values["blue"]

    resp = await ros.call(*SRV_SET_LIGHT, build, attempts=3, attempt_timeout=1.0)
    if int(resp.header.status.value) != COMMON_SUCCESS:
        raise RuntimeError(f"robot refused to set light {light}: {getattr(resp.header, 'message', '')}")
    return await get_light(light)
