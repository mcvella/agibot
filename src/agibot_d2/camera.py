"""Camera model for the D2 Max: the front color camera and the three time-of-flight depth cameras.

AgiBot's AimDK for the D2 documents none of these topics. They were read off a D2 Max Standard.
"""

import asyncio
import io
from typing import Any, ClassVar, Dict, List, Mapping, NamedTuple, Optional, Sequence, Tuple

import numpy as np
from PIL import Image
from typing_extensions import Self
from viam.components.camera import Camera
from viam.logging import getLogger
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.proto.component.camera import DistortionParameters, IntrinsicParameters
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_g2.lidar import to_pcd
from agibot_x2 import ros
from agibot_x2.camera import _captured_at, convert_image

LOGGER = getLogger(__name__)


class Source(NamedTuple):
    image: str  # sensor_msgs/Image
    info: Optional[str]  # sensor_msgs/CameraInfo
    cloud: Optional[str]  # sensor_msgs/PointCloud2
    depth: bool = False


CAMERAS: Dict[str, Source] = {
    # 1920x1080 NV12
    "front": Source("/aima/hal/camera/front/image_raw", "/aima/hal/camera/front/camera_info", None),
    # 240x156 float32 meters, and the same scene as points with a confidence
    "tof_left": Source("/aima/hal/tof/left/depth_image", "/aima/hal/tof/left/camera_info", "/aima/hal/tof/left/point_cloud", True),
    "tof_right": Source("/aima/hal/tof/right/depth_image", "/aima/hal/tof/right/camera_info", "/aima/hal/tof/right/point_cloud", True),
    "tof_back": Source("/aima/hal/tof/back/depth_image", "/aima/hal/tof/back/camera_info", "/aima/hal/tof/back/point_cloud", True),
}
IMAGE_TYPE = "sensor_msgs/msg/Image"
INFO_TYPE = "sensor_msgs/msg/CameraInfo"
CLOUD_TYPE = "sensor_msgs/msg/PointCloud2"
DOWNSCALES = (1, 2, 4)
# On the Standard the module shares a computer with the controller that balances the robot, and
# converting a 1920x1080 frame is the dearest thing it does. Half size is a quarter of the work.
DOWNSCALE = 2


def viam_distortion(model: str, d: Sequence[float]) -> Optional[DistortionParameters]:
    """A camera info's distortion as Viam names it, or None when Viam has no such model.

    viam-server fails the whole properties call on a model name it does not know. It knows
    Brown-Conrady, which is ROS's ``plumb_bob`` (k1, k2, p1, p2, k3) with the radial terms first.
    It has nothing for ``rational_polynomial``, the front camera's model.
    """
    if model == "plumb_bob" and len(d) >= 5:
        return DistortionParameters(model="brown_conrady", parameters=[d[0], d[1], d[4], d[2], d[3]])
    return None


def nv12_to_rgb(data: bytes, width: int, height: int, step: int = 0, downscale: int = 1) -> np.ndarray:
    """An NV12 frame as an (h, w, 3) uint8 RGB array, ``downscale`` times smaller each way.

    NV12 is a full-size brightness plane, then a half-size plane of color pairs, each pair shared by
    a 2x2 block of pixels. Halving the image therefore costs nothing: one color pair for each pixel
    kept. The conversion is BT.601 with video range, as OpenCV's NV12 conversion is.
    """
    step = step or width
    rows = height + height // 2
    if len(data) < step * rows:
        raise ValueError(f"NV12 image of {width}x{height} needs {step * rows} bytes, got {len(data)}")
    planes = np.frombuffer(data, dtype=np.uint8, count=step * rows).reshape(rows, step)
    luma = planes[:height, :width]
    chroma = planes[height:, : width - width % 2].reshape(height // 2, width // 2, 2)
    if downscale == 1:
        chroma = chroma.repeat(2, axis=0).repeat(2, axis=1)
        luma = luma[: chroma.shape[0], : chroma.shape[1]]
    else:
        luma = luma[::downscale, ::downscale]
        chroma = chroma[:: downscale // 2, :: downscale // 2]
        h, w = min(luma.shape[0], chroma.shape[0]), min(luma.shape[1], chroma.shape[1])
        luma, chroma = luma[:h, :w], chroma[:h, :w]
    y = (luma.astype(np.float32) - 16.0) * 1.164
    u = chroma[:, :, 0].astype(np.float32) - 128.0
    v = chroma[:, :, 1].astype(np.float32) - 128.0
    rgb = np.stack([y + 1.596 * v, y - 0.392 * u - 0.813 * v, y + 2.017 * u], axis=-1)
    return np.clip(rgb, 0.0, 255.0).astype(np.uint8)


def convert(msg: Any, jpeg_quality: int = 85, downscale: int = 1) -> Tuple[bytes, CameraMimeType]:
    """A sensor_msgs/Image as JPEG, or as a Viam depth map for a depth image."""
    if str(msg.encoding).lower() != "nv12":
        return convert_image(msg, jpeg_quality)
    rgb = nv12_to_rgb(bytes(msg.data), int(msg.width), int(msg.height), int(getattr(msg, "step", 0) or 0), downscale)
    out = io.BytesIO()
    Image.fromarray(rgb, "RGB").save(out, format="JPEG", quality=jpeg_quality)
    return out.getvalue(), CameraMimeType.JPEG


class D2Camera(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:d2-camera"

    def __init__(self, name: str):
        super().__init__(name)
        self.camera = "front"
        self.source = CAMERAS[self.camera]
        self.jpeg_quality = 85
        self.downscale = DOWNSCALE
        self.timeout_s = 2.0
        self._size: Optional[Tuple[int, int]] = None

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        camera = attrs.get("camera", "front")
        if camera not in CAMERAS:
            raise ValueError(f"camera must be one of {sorted(CAMERAS)}, got {camera!r}")
        if attrs.get("downscale", DOWNSCALE) not in DOWNSCALES:
            raise ValueError(f"downscale must be one of {list(DOWNSCALES)}, got {attrs.get('downscale')!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.camera = str(attrs.get("camera", "front"))
        self.source = CAMERAS[self.camera]
        self.jpeg_quality = int(attrs.get("jpeg_quality", 85))
        self.downscale = int(attrs.get("downscale", DOWNSCALE))
        self.timeout_s = float(attrs.get("timeout_ms", 2000)) / 1000.0
        self._size = None

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        if filter_source_names and self.camera not in filter_source_names:
            return [], ResponseMetadata()
        msg = await ros.latest(self.source.image, IMAGE_TYPE, self.timeout_s, max_age=1.0)
        self._size = (int(msg.width), int(msg.height))
        data, mime = await asyncio.to_thread(convert, msg, self.jpeg_quality, self.downscale)
        meta = ResponseMetadata()
        _captured_at(msg, meta)
        return [NamedImage(self.camera, data, mime)], meta

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        if self.source.cloud is None:
            raise NotImplementedError(f"the {self.camera} camera has no point cloud; the tof cameras and the d2-lidar model do")
        cloud = await ros.latest(self.source.cloud, CLOUD_TYPE, self.timeout_s, max_age=1.0)
        return await asyncio.to_thread(to_pcd, cloud), CameraMimeType.PCD

    async def _info(self) -> Any:
        assert self.source.info is not None
        return await ros.latest(self.source.info, INFO_TYPE, timeout=max(self.timeout_s, 2.5))

    async def _image_size(self) -> Tuple[int, int]:
        if self._size is None:
            msg = await ros.latest(self.source.image, IMAGE_TYPE, self.timeout_s, max_age=1.0)
            self._size = (int(msg.width), int(msg.height))
        return self._size

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        mime = CameraMimeType.VIAM_RAW_DEPTH if self.source.depth else CameraMimeType.JPEG
        props = Camera.Properties(supports_pcd=self.source.cloud is not None, mime_types=[mime])
        if self.source.info is None:
            return props
        try:
            info = await self._info()
            width, height = await self._image_size()
            # The front camera's info describes a 2560x1440 image and its images are 1920x1080: the
            # whole view made smaller, as the robot's factory calibration confirms (its 1920x1080
            # intrinsics are the camera info's times 0.75). Depth images are served at full size.
            downscale = 1 if self.source.depth else self.downscale
            sx = width / float(info.width) / downscale
            sy = height / float(info.height) / downscale
            k = list(info.k)
            props.intrinsic_parameters.CopyFrom(
                IntrinsicParameters(
                    width_px=width // downscale,
                    height_px=height // downscale,
                    focal_x_px=k[0] * sx,
                    focal_y_px=k[4] * sy,
                    center_x_px=k[2] * sx,
                    center_y_px=k[5] * sy,
                )
            )
            distortion = viam_distortion(str(info.distortion_model), [float(v) for v in info.d])
            if distortion is not None:
                props.distortion_parameters.CopyFrom(distortion)
        except Exception as e:  # noqa: BLE001 - properties are best effort
            LOGGER.debug("camera properties: %s", e)
        return props

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "info":
            info: Any = None
            if self.source.info is not None:
                try:
                    info = ros.to_plain(await self._info())
                except TimeoutError as e:
                    info = str(e)
            return {"camera": self.camera, "topics": self.source._asdict(), "camera_info": info}
        raise NotImplementedError(f"unknown command {command.get('command')!r}; supported: info")
