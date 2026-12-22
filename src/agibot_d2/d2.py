"""Generic component for the whole D2 Max: status, motion modes, docking, lights and raw joint states."""

import asyncio
from typing import Any, ClassVar, Dict, Mapping, Optional

from typing_extensions import Self
from viam.components.generic import Generic
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_x2 import ros
from agibot_x2.base import velocity_stream

from . import aimdk
from .power_sensor import battery

COMMANDS = [
    "status",
    "state",
    "get_mode",
    "set_mode",
    "dock",
    "joint_states",
    "get_lights",
    "set_light",
    "ros_graph",
    "ros_stats",
]


class D2(Generic, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2"

    def __init__(self, name: str):
        super().__init__(name)

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        struct_to_dict(config.attributes)

    async def status(self) -> Dict[str, Any]:
        state = await aimdk.robot_state()
        dig = aimdk.dig
        out: Dict[str, Any] = {
            "mode": dig(state, "mc_robot_status", "mode"),
            "emergency_stop": state.get("emergency_stop_state"),
            "control_source": dig(state, "control_center_status", "control_source"),
            "charge_input": dig(state, "pdu_charge_state", "charge_input_state"),
            "battery_percent": battery(state).get("percent"),
            "docking": {k: dig(state, "docking_status", k) for k in ("state", "result", "issue", "event")},
            "wifi": {k: dig(state, "wifi_state", k) for k in ("network_ok", "ssid", "signal_level_dbm")},
            "software_version": dig(state, "device_info", "software_version"),
            "walking": velocity_stream().moving,
        }
        temps = [
            float(j.get(k) or 0.0)
            for j in dig(state, "joint_states", "joints", default=[]) or []
            if isinstance(j, Mapping)
            for k in ("coil_temp", "motor_temp")
        ]
        out["hottest_joint_c"] = max(temps) if temps else None
        out["sensor_rates_hz"] = {
            str(r.get("component")): {"actual": r.get("actual_frame_rate_hz"), "expected": r.get("expected_frame_rate_hz")}
            for r in state.get("frame_rate_statuses") or []
            if isinstance(r, Mapping)
        }
        return out

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "status":
            return await self.status()
        if cmd == "state":
            return {"state": aimdk.scrub(await aimdk.robot_state())}
        if cmd == "get_mode":
            mode, status = await aimdk.query_mode()
            return {"mode": mode, "mode_status": aimdk.ACTION_STATUS.get(status, status)}
        if cmd == "set_mode":
            mode = str(command.get("mode", ""))
            if not aimdk.is_walk_mode(mode):
                velocity_stream().set(0.0, 0.0, 0.0)
            await aimdk.set_mode(mode)
            return {"mode": mode}
        if cmd == "dock":
            velocity_stream().set(0.0, 0.0, 0.0)
            return await aimdk.start_docking()
        if cmd == "joint_states":
            return await aimdk.read_joint_states()
        if cmd == "get_lights":
            return {"lights": [await aimdk.get_light(name) for name in aimdk.LIGHTS]}
        if cmd == "set_light":
            return await aimdk.set_light(command.get("light"), command)  # type: ignore[arg-type]
        if cmd == "ros_graph":
            result: Dict[str, Any] = {"environment": ros.environment()}
            graph = ros.backend().graph()
            prefix = command.get("prefix")
            if prefix:
                for key in ("topics", "services"):
                    graph[key] = {k: v for k, v in graph[key].items() if k.startswith(str(prefix))}
            result.update(graph)
            return result
        if cmd == "ros_stats":
            out: Dict[str, Any] = {"read": ros.stats()}
            seconds = float(command.get("seconds", 0) or 0)
            if seconds > 0:
                out["rates"] = await asyncio.to_thread(ros.measure, min(seconds, 10.0))
            return out
        raise NotImplementedError(f"unknown command {cmd!r}; supported: {', '.join(COMMANDS)}")
