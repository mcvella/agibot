"""Switch for AgiBot's voice assistant on the X2 Ultra: the voice agent's run mode.

Position ``i`` is ``aimdk.AGENT_RUN_MODES[i]``: 0 ``no_voice``, 1 ``only_voice``, 2 ``normal``.
Whenever it is configured, the switch sets ``default_mode`` (``only_voice`` unless configured),
so the voice assistant is off while the module runs unless asked for.
"""

import asyncio
import threading
from typing import Any, ClassVar, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.switch import Switch
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import struct_to_dict

from . import aimdk

LOGGER = getLogger(__name__)

DEFAULT_MODE = "only_voice"


class X2VoiceAssistant(Switch, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-voice-assistant"

    def __init__(self, name: str):
        super().__init__(name)
        self.default_mode = DEFAULT_MODE
        self._lock = threading.Lock()  # one run-mode request at a time, so they land in order
        self._mode: Optional[str] = None  # the mode the agent last accepted
        self._error: Optional[str] = None
        self._startup: Optional[threading.Thread] = None

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        mode = struct_to_dict(config.attributes).get("default_mode", DEFAULT_MODE)
        if mode not in aimdk.AGENT_RUN_MODES:
            raise ValueError(f"default_mode must be one of {', '.join(aimdk.AGENT_RUN_MODES)}, not {mode!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        self.default_mode = str(struct_to_dict(config.attributes).get("default_mode", DEFAULT_MODE))
        # In the background: the agent can take a few seconds to answer, and the X2 EDU has none.
        self._startup = threading.Thread(target=self._set_default, name="x2-voice-agent", daemon=True)
        self._startup.start()

    def _apply(self, mode: str) -> None:
        with self._lock:
            try:
                aimdk.set_agent_run_mode_sync(mode)
            except Exception as e:
                self._error = str(e)
                raise
            self._mode, self._error = mode, None

    def _set_default(self) -> None:
        try:
            self._apply(self.default_mode)
            LOGGER.info("set the X2's voice agent to %s", self.default_mode)
        except Exception as e:  # noqa: BLE001 - get_position reports it
            LOGGER.warning("could not set the X2's voice agent to %s: %s (the X2 EDU has no voice agent)", self.default_mode, e)

    async def set_position(self, position: int, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        if not 0 <= position < len(aimdk.AGENT_RUN_MODES):
            raise ValueError(f"position must be 0 to {len(aimdk.AGENT_RUN_MODES) - 1} ({', '.join(aimdk.AGENT_RUN_MODES)})")
        await asyncio.to_thread(self._apply, aimdk.AGENT_RUN_MODES[position])

    async def get_position(self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> int:
        # The agent has no way to read its run mode back, so this is the mode it last accepted.
        startup = self._startup
        if self._mode is None and startup is not None and startup.is_alive():
            await asyncio.to_thread(startup.join, 30)
        if self._mode is None:
            reason = f": {self._error}" if self._error else ""
            raise RuntimeError(f"the X2's voice agent hasn't accepted a run mode{reason}")
        return aimdk.AGENT_RUN_MODES.index(self._mode)

    async def get_number_of_positions(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[int, Sequence[str]]:
        return len(aimdk.AGENT_RUN_MODES), list(aimdk.AGENT_RUN_MODES)
