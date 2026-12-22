"""Power sensor model for the D2 Max, from the battery part of the robot state snapshot.

The app's power sensor card reads battery charge through ``GetBatteryPercent``; the G2 power
sensor module adds that RPC to the SDK's power sensor service, and importing it here makes sure
it is installed for the D2 too.
"""

from typing import Any, ClassVar, Dict, List, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.power_sensor import PowerSensor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes

from agibot_g2 import power_sensor as _g2_power_sensor  # noqa: F401 - installs the battery RPCs

from . import aimdk

# The robot has up to three packs.
PACKS = ("battery1", "battery2", "battery3")


def _num(v: Any) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def packs(state: Mapping[str, Any]) -> List[Dict[str, Any]]:
    """Each pack the robot reports, in volts, amps and degrees. The snapshot has them in thousandths and tenths."""
    out: List[Dict[str, Any]] = []
    for name in PACKS:
        b = aimdk.dig(state, "pmu_state", name)
        if not isinstance(b, Mapping):
            continue
        out.append(
            {
                "name": name,
                "in_place": bool(b.get("inplace")),
                "percent": _num(b.get("remaining_capacity_percent")),
                "volts": (_num(b.get("voltage_millivolts")) or 0.0) / 1000.0,
                "amps": (_num(b.get("current_milliamps")) or 0.0) / 1000.0,
                "temperature_c": (_num(b.get("temperature_tenths_celsius")) or 0.0) / 10.0,
            }
        )
    return out


def battery(state: Mapping[str, Any]) -> Dict[str, Any]:
    """Volts, amps, percent and temperature of the battery, and whether a charger is connected.

    The robot's own total comes first. Where it is missing or zero, the first pack in place stands
    in for it, as it does in AgiBot's SDK. ``amps`` is positive while charging, as the robot has it.
    """
    info = aimdk.dig(state, "pmu_state", "battery_pack_info", default={}) or {}
    out: Dict[str, Any] = {
        "volts": _num(info.get("voltage_volts")),
        "amps": _num(info.get("current_amps")),
        "percent": _num(info.get("remaining_capacity_percent")),
        "temperature_c": _num(info.get("temperature_celsius")),
        "remaining_mah": _num(info.get("remaining_capacity_mah")),
    }
    if not out["volts"]:
        pack = next((p for p in packs(state) if p["in_place"]), None)
        if pack is not None:
            out.update({k: pack[k] for k in ("volts", "amps", "percent", "temperature_c")})
    charge_input = aimdk.dig(state, "pdu_charge_state", "charge_input_state")
    out["charge_input"] = charge_input
    out["charging"] = charge_input != aimdk.CHARGE_NONE if charge_input else (out["amps"] or 0.0) > 0.0
    return out


class D2PowerSensor(PowerSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-power"

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        pass

    async def _battery(self) -> Dict[str, Any]:
        b = battery(await aimdk.robot_state())
        if b["volts"] is None and b["percent"] is None:
            raise RuntimeError("the robot state has no battery in it yet")
        return b

    async def get_battery_percent(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[float, bool]:
        """Charge (0-100) and whether a charger is connected."""
        b = await self._battery()
        return b["percent"] or 0.0, bool(b["charging"])

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> PowerSensor.Properties:
        return PowerSensor.Properties(is_battery_percent_supported=True, is_charging_supported=True)

    async def get_voltage(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Tuple[float, bool]:
        return (await self._battery())["volts"] or 0.0, False

    async def get_current(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Tuple[float, bool]:
        # The robot reports + for charging and - for discharging; report what the robot draws.
        amps = (await self._battery())["amps"]
        return -amps if amps else 0.0, False

    async def get_power(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        b = await self._battery()
        return (b["volts"] or 0.0) * (-b["amps"] if b["amps"] else 0.0)

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        state = await aimdk.robot_state()
        b = battery(state)
        volts, amps = b["volts"] or 0.0, (-b["amps"] if b["amps"] else 0.0)
        return {
            "volts": volts,
            "amps": amps,
            "watts": volts * amps,
            "battery_percent": b["percent"],
            "charging": bool(b["charging"]),
            "charge_input": b["charge_input"],
            "battery_remaining_mah": b["remaining_mah"],
            "battery_temperature_c": b["temperature_c"],
            "packs": packs(state),
        }

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "raw":
            state = await aimdk.robot_state()
            return {"pmu_state": aimdk.scrub(state.get("pmu_state")), "pdu_charge_state": aimdk.scrub(state.get("pdu_charge_state"))}
        raise NotImplementedError(f"unknown command {command.get('command')!r}; supported: raw")
