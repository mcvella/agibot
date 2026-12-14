"""Lidar model for the X2's chest lidar. Serves ``/aima/hal/sensor/lidar_chest_front/lidar_pointcloud`` as PCD."""

import asyncio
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

from agibot_g2.lidar import _fields, _records, lidar_images, to_pcd, to_points

from . import ros

TOPIC = "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud"
# The lidar is mounted on its side: AgiBot's description turns its frame -90 degrees about the
# forward axis, so its +Y points down and +Z to the left. This takes its points to the torso's axes
# (+X forward, +Y left, +Z up), which the images are drawn in. Point clouds stay in the lidar's frame.
TO_TORSO = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
TYPE = "sensor_msgs/msg/PointCloud2"

# The lidar stamps each point with the nanoseconds since its scan began.
POINT_TIME_FIELD = "timestamp"


def _scan_start_ns(cloud: Any) -> Optional[int]:
    """When the scan began, from the message's header, in nanoseconds on the robot's clock. None when it has no stamp."""
    stamp = getattr(getattr(cloud, "header", None), "stamp", None)
    sec, nanosec = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
    if not isinstance(sec, int) or not isinstance(nanosec, int) or sec <= 0:
        return None
    return sec * 1_000_000_000 + nanosec


def to_timed_pcd(cloud: Any, point_times: bool = True, stamp: bool = False) -> bytes:
    """A binary PCD with what a consumer needs to know when the scan was taken.

    With point_times it has x, y, z, intensity and time, sorted by time. time is the seconds from
    the scan's first point to this one. A scan takes about 95 ms to sweep, so a consumer that knows
    how the lidar moved meanwhile can put each point where it was seen from.

    With stamp the header begins with a comment, "# stamp_ns <n>": when the first point of the
    cloud was measured, in nanoseconds on the robot's clock. A consumer that polls gets the newest
    scan up to a scan period after it was taken, and this is how it can tell when that was. PCD
    readers skip a comment, so one that does not know the line is not affected.

    A cloud without the lidar's point time field gets no time field, and its stamp is the start of
    the scan. A message without a header stamp gets no comment.
    """
    start_ns = _scan_start_ns(cloud) if stamp else None
    if POINT_TIME_FIELD not in _fields(cloud):
        comment = f"# stamp_ns {start_ns}\n" if start_ns is not None else ""
        return comment.encode() + to_pcd(cloud)
    points, names = to_points(cloud)
    times = _records(cloud, ["x", "y", "z", POINT_TIME_FIELD])
    kept = times[~(np.isnan(times["x"]) | np.isnan(times["y"]) | np.isnan(times["z"]))][POINT_TIME_FIELD].astype(np.float64)
    first = float(kept.min()) if len(kept) else 0.0
    if point_times:
        out = np.empty((len(points), len(names) + 1), dtype="<f4")
        out[:, :-1] = points
        out[:, -1] = (kept - first) * 1e-9 if len(kept) else 0.0
        out = out[np.argsort(out[:, -1], kind="stable")]
        names = names + ["time"]
    else:
        out = points
    comment = f"# stamp_ns {start_ns + int(round(first))}\n" if start_ns is not None else ""
    k = len(names)
    header = (
        f"{comment}"
        "VERSION .7\n"
        f"FIELDS {' '.join(names)}\n"
        f"SIZE {' '.join(['4'] * k)}\n"
        f"TYPE {' '.join(['F'] * k)}\n"
        f"COUNT {' '.join(['1'] * k)}\n"
        f"WIDTH {len(out)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(out)}\n"
        "DATA binary\n"
    )
    return header.encode() + out.tobytes()


class X2Lidar(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-lidar"

    def __init__(self, name: str):
        super().__init__(name)
        self.timeout_s = 2.0
        self.image_size_px = 640
        self.image_range_m = 10.0
        self.point_times = False

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.timeout_s = float(attrs.get("timeout_ms", 2000)) / 1000.0
        self.image_size_px = int(attrs.get("image_size_px", 640))
        self.image_range_m = float(attrs.get("image_range_m", 10.0))
        self.point_times = bool(attrs.get("point_times", False))

    async def _latest(self) -> Any:
        return await ros.latest(TOPIC, TYPE, self.timeout_s, max_age=1.0)

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        cloud = await self._latest()
        # a caller can ask for the times of one cloud, so that turning them on for a SLAM service
        # does not change what every other reader of this lidar gets
        asked = extra or {}
        point_times = bool(asked.get("point_times", self.point_times))
        stamp = bool(asked.get("stamp", False))
        if not point_times and not stamp:
            return await asyncio.to_thread(to_pcd, cloud), CameraMimeType.PCD
        return await asyncio.to_thread(to_timed_pcd, cloud, point_times, stamp), CameraMimeType.PCD

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        cloud = await self._latest()
        images = await lidar_images(cloud, "chest", filter_source_names, self.image_size_px, self.image_range_m, turn=TO_TORSO)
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
