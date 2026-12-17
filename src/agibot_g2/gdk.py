"""Shared access to the AgiBot GDK (``agibot_gdk``).

The GDK talks DDS to the robot's controllers. Each interface object
(``RobotBody``, ``MotionControl``, ``Camera``...) needs a moment after
construction before it has data, so this module creates each one once per
process, on first use, and every component shares it.

GDK calls block, so components call them through :func:`call`, which runs them
in a worker thread.
"""

import asyncio
import importlib
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from viam.logging import getLogger

LOGGER = getLogger(__name__)

# Seconds to wait after constructing each interface, per the GDK docs.
_INIT_WAIT = {
    "Robot": 2.0,
    "RobotBody": 1.0,
    "MotionControl": 1.0,
    "Imu": 2.0,
    "Camera": 3.0,
    "Lidar": 1.0,
    "Slam": 1.0,
    "Pnc": 1.0,
    "Map": 1.0,
    "TF": 2.0,
    "UltrasonicRadar": 1.0,
}

_lock = threading.Lock()
_module: Any = None
_interfaces: Dict[str, Any] = {}


class GdkUnavailableError(RuntimeError):
    pass


def sdk() -> Any:
    """Return the ``agibot_gdk`` module, importing it on first use."""
    global _module
    if _module is None:
        name = os.environ.get("AGIBOT_GDK_MODULE", "agibot_gdk")
        try:
            _module = importlib.import_module(name)
        except ImportError as e:
            raise GdkUnavailableError(
                f"cannot import {name}: {e}. Run the module on the G2 (or a PC with the GDK installed) "
                "and make sure the GDK env.sh is found; see the README."
            ) from e
        # Every GDK example calls gdk_init() before creating interfaces; without it
        # Pnc and the others log "GDK is not initialized" and return defaults.
        init = getattr(_module, "gdk_init", None)
        if init is not None:
            LOGGER.info("agibot_gdk.gdk_init() -> %s", init())
    return _module


def interface(name: str) -> Any:
    """Return the shared GDK interface object ``agibot_gdk.<name>()``."""
    with _lock:
        obj = _interfaces.get(name)
        if obj is None:
            mod = sdk()
            LOGGER.info("creating agibot_gdk.%s", name)
            obj = getattr(mod, name)()
            wait = float(os.environ.get("AGIBOT_GDK_INIT_WAIT", _INIT_WAIT.get(name, 1.0)))
            if wait > 0:
                time.sleep(wait)
            _interfaces[name] = obj
        return obj


# Commands that go out one at a time. The arms, waist, head and grippers share one GDK object, and
# two of these at once from different threads fail with "std::future_error: Broken promise".
_ONE_AT_A_TIME = frozenset({"joint_control_request", "joint_servo_control", "move_end_effector_joint"})
_command_lock = threading.Lock()


def call_blocking(name: str, method: str, *args: Any) -> Any:
    """Call ``agibot_gdk.<name>().<method>(*args)`` on this thread."""
    fn = getattr(interface(name), method)
    if method in _ONE_AT_A_TIME:
        with _command_lock:
            return fn(*args)
    return fn(*args)


async def call(name: str, method: str, *args: Any) -> Any:
    """Call ``agibot_gdk.<name>().<method>(*args)`` in a worker thread."""
    return await asyncio.to_thread(call_blocking, name, method, *args)


async def run(fn: Callable[[], Any]) -> Any:
    return await asyncio.to_thread(fn)


def describe_api(match: str = "") -> Dict[str, Any]:
    """List the installed ``agibot_gdk``'s classes and their methods, with pybind signatures.

    ``match`` keeps only names (class or method) that contain it, case-insensitively.
    """
    mod = sdk()
    match = match.lower()
    out: Dict[str, Any] = {"module_file": str(getattr(mod, "__file__", "")), "version": str(getattr(mod, "__version__", ""))}
    for cname in sorted(n for n in dir(mod) if not n.startswith("_")):
        obj = getattr(mod, cname)
        if not isinstance(obj, type):
            if not match or match in cname.lower():
                out[cname] = repr(obj)[:200]
            continue
        members = {}
        for m in sorted(n for n in dir(obj) if not n.startswith("_")):
            if match and match not in cname.lower() and match not in m.lower():
                continue
            doc = (getattr(getattr(obj, m, None), "__doc__", "") or "").strip().splitlines()
            members[m] = doc[0][:300] if doc else ""
        if members or not match or match in cname.lower():
            out[cname] = members
    return out


def describe_doc(name: str, search: str = "", chars: int = 500, limit: int = 12) -> Dict[str, Any]:
    """Full docstring of ``agibot_gdk.<name>`` (``Class`` or ``Class.method``), plus GDK files whose name mentions it."""
    obj: Any = sdk()
    for part in [p for p in name.split(".") if p]:
        obj = getattr(obj, part, None)
    out: Dict[str, Any] = {"doc": getattr(obj, "__doc__", "") or ""}
    if isinstance(obj, type):
        out["members"] = {m: repr(getattr(obj, m, None))[:200] for m in dir(obj) if not m.startswith("_")}
    root = os.path.dirname(os.path.dirname(os.path.dirname(str(getattr(sdk(), "__file__", "")))))
    key = (search or name.split(".")[-1]).lower()
    hits: List[str] = []
    snippets: List[str] = []
    docs: List[Dict[str, str]] = []
    for dirpath, _dirs, files in os.walk(root):
        for f in files:
            if f == "search_index.json":
                docs.extend(_search_index(os.path.join(dirpath, f), key, chars))
                continue
            if f.endswith((".py", ".pyi", ".md", ".h", ".hpp", ".txt", ".json")):
                fp = os.path.join(dirpath, f)
                try:
                    with open(fp, errors="ignore") as fh:
                        text = fh.read()
                except OSError:
                    continue
                lower = text.lower()
                if key and key in lower:
                    hits.append(fp)
                    start = 0
                    while len(snippets) < limit:
                        i = lower.find(key, start)
                        if i < 0:
                            break
                        snippets.append(f"{fp}: " + text[max(0, i - 300) : i + chars])
                        start = i + len(key)
        if len(hits) > 50:
            break
    out["root"] = root
    out["files_mentioning"] = hits
    out["snippets"] = snippets
    out["docs"] = docs[:limit]
    return out


def _search_index(path: str, key: str, chars: int) -> List[Dict[str, str]]:
    """Sections of the GDK's HTML docs (mkdocs search index) whose title or text mentions key, as plain text."""
    import html
    import json
    import re

    try:
        with open(path, errors="ignore") as fh:
            index = json.load(fh)
    except (OSError, ValueError):
        return []
    out = []
    for d in index.get("docs", []):
        title, text = str(d.get("title", "")), str(d.get("text", ""))
        if key in title.lower() or key in text.lower():
            plain = html.unescape(re.sub(r"<[^>]+>", " ", text))
            plain = re.sub(r"[ \t]+", " ", plain)
            out.append(
                {"location": str(d.get("location", "")), "title": html.unescape(re.sub(r"<[^>]+>", "", title)), "text": plain[:chars]}
            )
    # Sections whose title names the key first.
    out.sort(key=lambda d: key not in d["title"].lower())
    return out


def reset_for_tests(module: Optional[Any] = None) -> None:
    global _module
    with _lock:
        _interfaces.clear()
        _module = module


def get(obj: Any, key: str, default: Any = None) -> Any:
    """Read ``key`` from a GDK result that may be a dict or an object."""
    if obj is None:
        return default
    if isinstance(obj, dict):
        return obj.get(key, default)
    return getattr(obj, key, default)


def to_plain(obj: Any, depth: int = 0) -> Any:
    """Convert a GDK result (dicts, pybind objects, lists) into JSON-friendly values."""
    if depth > 8:
        return str(obj)
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, (bytes, bytearray)):
        return f"<{len(obj)} bytes>"
    if isinstance(obj, dict):
        return {str(k): to_plain(v, depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_plain(v, depth + 1) for v in obj]
    if hasattr(obj, "name") and hasattr(obj, "value") and type(obj).__name__.endswith("Type"):
        return str(obj.name)
    attrs = [a for a in dir(obj) if not a.startswith("_")]
    out = {}
    for a in attrs:
        try:
            v = getattr(obj, a)
        except Exception:  # noqa: BLE001 - pybind properties can throw
            continue
        if callable(v):
            continue
        out[a] = to_plain(v, depth + 1)
    if not out:
        return str(obj)
    return out


def joint_states(state: Any) -> Dict[str, Dict[str, float]]:
    """Parse ``RobotBody.get_state("body_joint_states")`` into ``{name: {position, velocity, effort}}``.

    The GDK returns ``{"nums": n, "states": [{"name", "position", "velocity", "effort"}, ...]}``.
    A ROS-style ``{"name": [...], "position": [...]}`` layout is accepted too.
    """
    out: Dict[str, Dict[str, float]] = {}
    states = get(state, "states")
    if states is not None:
        for s in states:
            name = get(s, "name")
            if name is None:
                continue
            out[str(name)] = {
                "position": float(get(s, "position", 0.0) or 0.0),
                "velocity": float(get(s, "velocity", 0.0) or 0.0),
                "effort": float(get(s, "effort", 0.0) or 0.0),
            }
        return out
    names: List[Any] = get(state, "name") or []
    for i, name in enumerate(names):
        row = {}
        for key in ("position", "velocity", "effort"):
            values = get(state, key) or []
            row[key] = float(values[i]) if i < len(values) else 0.0
        out[str(name)] = row
    return out


def has(name: str) -> bool:
    return hasattr(sdk(), name)


def body_interface() -> str:
    """The body interface: ``Robot`` in current GDKs, ``RobotBody`` in the v2.1.0 docs."""
    return "Robot" if has("Robot") else "RobotBody"


def motion_interface() -> str:
    """Joint control and motion status: ``Robot`` in current GDKs, ``MotionControl`` in older ones."""
    return "Robot" if has("Robot") else "MotionControl"


async def read_joint_states() -> Dict[str, Dict[str, float]]:
    if body_interface() == "Robot":
        return joint_states(await call("Robot", "get_joint_states"))
    return joint_states(await call("RobotBody", "get_state", "body_joint_states"))


async def whole_body_status() -> Any:
    if body_interface() == "Robot":
        return await call("Robot", "get_whole_body_status")
    return await call("RobotBody", "get_state", "whole_body_status")


async def end_state() -> Any:
    if body_interface() == "Robot":
        return await call("Robot", "get_end_state")
    return await call("RobotBody", "get_end_state", "end_state")


def enum(enum_name: str, member: str) -> Any:
    """Return ``agibot_gdk.<enum_name>.<member>``."""
    e = getattr(sdk(), enum_name)
    try:
        return getattr(e, member)
    except AttributeError as err:
        valid = [m for m in dir(e) if m.startswith("k")]
        raise ValueError(f"unknown {enum_name} {member!r}; valid: {valid}") from err
