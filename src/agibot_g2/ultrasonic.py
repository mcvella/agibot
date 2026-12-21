"""One of the G2 chassis's ultrasonic radars, from ``agibot_gdk.UltrasonicRadar``, as a sensor or a camera.

Like ``viam:ultrasonic``, one component per radar: the sensor reports ``distance`` in meters and the
camera serves a point cloud of one point, ``distance`` out along its +z, so a frame on the base puts it
where the radar points and obstacle avoidance can use it.

The GDK returns ``{"timestamp_ns", "ultrasonic_radar_datas": [{"id", "distance_mm", "fault_state"}]}``.
G2-Genie has eight, ids 0 to 7. A radar with no echo reads 65535 mm.
"""

from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from typing_extensions import Self
from viam.components.camera import Camera
from viam.components.sensor import Sensor
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, struct_to_dict

from . import gdk
from .lidar import pcd

NO_ECHO_MM = 65535


def _id(attrs: Mapping[str, Any]) -> int:
    raw = attrs.get("id")
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or raw < 0 or raw != int(raw):
        raise ValueError(f"id must be the radar's id (0, 1, ...), got {raw!r}")
    return int(raw)


def reading(data: Any, radar_id: int) -> Tuple[Optional[float], int]:
    """Distance in meters (None with no echo or a fault) and the fault state of radar ``radar_id``."""
    radars = gdk.get(data, "ultrasonic_radar_datas") or []
    for d in radars:
        if int(gdk.get(d, "id")) == radar_id:
            mm = int(gdk.get(d, "distance_mm", NO_ECHO_MM))
            fault = int(gdk.get(d, "fault_state", 0))
            return (None if fault or mm >= NO_ECHO_MM else mm / 1000.0), fault
    raise ValueError(f"no ultrasonic radar with id {radar_id}; the robot has {sorted(int(gdk.get(d, 'id')) for d in radars)}")


class _Radar:
    """Construction, config and the GDK read shared by both models."""

    def __init__(self, name: str):
        super().__init__(name)  # type: ignore[call-arg]
        self.radar_id = 0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        r = cls(config.name)
        r.reconfigure(config, dependencies)
        return r

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        _id(struct_to_dict(config.attributes))
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        self.radar_id = _id(struct_to_dict(config.attributes))

    async def _read(self) -> Tuple[Optional[float], int]:
        return reading(await gdk.call("UltrasonicRadar", "get_latest_ultrasonic_radar"), self.radar_id)


class G2Ultrasonic(_Radar, Sensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-ultrasonic"

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        distance, fault = await self._read()
        return {"distance": distance, "fault": fault}


class G2UltrasonicCamera(_Radar, Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-ultrasonic-camera"

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        distance, _ = await self._read()
        points = np.array([[0.0, 0.0, distance]] if distance is not None else np.empty((0, 3)), dtype=np.float32)
        return pcd(points), CameraMimeType.PCD

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        raise NotImplementedError("an ultrasonic camera has no images, only GetPointCloud")

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        return Camera.Properties(supports_pcd=True)
