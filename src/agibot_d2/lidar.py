"""Lidar model for the D2 Max's RoboSense Airy lidars. Serves their ``sensor_msgs/PointCloud2`` topics as PCD."""

import asyncio
import math
from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from typing_extensions import Self
from viam.components.camera import Camera
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_g2.lidar import lidar_images, parse_crop, to_pcd
from agibot_x2 import ros

# The D2 Max Standard has the front lidar. The flagship has a rear one too, on its second computer:
# the robot's terrain mapping is configured to read it from the topic here.
LIDARS = {
    "front": "/aima/hal/lidar/front/point_cloud",
    "rear": "/orin/hal/lidar/rear/point_cloud",
}
TYPE = "sensor_msgs/msg/PointCloud2"
# The front lidar looks forward along its own +Z and is rolled 15 degrees about it. This takes its
# points to the body's axes (+X forward, +Y left, +Z up), which the images are drawn in. Point
# clouds stay in the lidar's frame. The rear lidar's mount is not known, so its images are not turned.
_ROLL = math.radians(15.0)
TO_BODY = {"front": np.array([[0.0, 0.0, 1.0], [math.cos(_ROLL), math.sin(_ROLL), 0.0], [-math.sin(_ROLL), math.cos(_ROLL), 0.0]])}


def topic(lidar: str) -> str:
    return LIDARS[lidar]


class D2Lidar(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-lidar"

    def __init__(self, name: str):
        super().__init__(name)
        self.lidar = "front"
        self.timeout_s = 2.0
        self.image_size_px = 640
        self.image_range_m = 10.0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        lidar = struct_to_dict(config.attributes).get("lidar", "front")
        if lidar not in LIDARS:
            raise ValueError(f"lidar must be one of {list(LIDARS)}, got {lidar!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.lidar = str(attrs.get("lidar", "front"))
        self.timeout_s = float(attrs.get("timeout_ms", 2000)) / 1000.0
        self.image_size_px = int(attrs.get("image_size_px", 640))
        self.image_range_m = float(attrs.get("image_range_m", 10.0))

    async def _latest(self) -> Any:
        return await ros.latest(topic(self.lidar), TYPE, self.timeout_s, max_age=1.0)

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        # a caller that uses part of the cloud says which (extra.crop), so the rest never crosses gRPC
        crop = parse_crop(extra)
        return await asyncio.to_thread(to_pcd, await self._latest(), crop), CameraMimeType.PCD

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        cloud = await self._latest()
        images = await lidar_images(
            cloud, self.lidar, filter_source_names, self.image_size_px, self.image_range_m, turn=TO_BODY.get(self.lidar)
        )
        return images, ResponseMetadata()

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        return Camera.Properties(supports_pcd=True, mime_types=[CameraMimeType.JPEG])

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "info":
            cloud = await self._latest()
            return {
                "frame_id": str(cloud.header.frame_id),
                "width": int(cloud.width),
                "height": int(cloud.height),
                "point_step": int(cloud.point_step),
                "fields": [str(f.name) for f in cloud.fields],
            }
        raise NotImplementedError(f"command {command.get('command')!r} not implemented; supported commands: info")
