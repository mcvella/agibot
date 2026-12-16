"""Camera model for the G2's cameras, through ``agibot_gdk.Camera``."""

import asyncio
import io
import struct
import sys
from array import array
from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from PIL import Image
from typing_extensions import Self
from viam.components.camera import Camera
from viam.logging import getLogger
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.proto.component.camera import IntrinsicParameters
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk

LOGGER = getLogger(__name__)

# Config name -> agibot_gdk.CameraType members, newest GDK first (older GDKs named the hand
# cameras kHandLeft/kHandRight and the back fisheye kHeadCenterFisheye).
CAMERAS: Dict[str, Tuple[str, ...]] = {
    "head_color": ("kHeadColor",),
    "head_depth": ("kHeadDepth",),
    "head_stereo_left": ("kHeadStereoLeft",),
    "head_stereo_right": ("kHeadStereoRight",),
    "head_back_fisheye": ("kHeadBackFisheye", "kHeadCenterFisheye"),
    "head_center_fisheye": ("kHeadCenterFisheye", "kHeadBackFisheye"),
    "head_left_fisheye": ("kHeadLeftFisheye",),
    "head_right_fisheye": ("kHeadRightFisheye",),
    "hand_left": ("kHandLeftColor", "kHandLeft"),
    "hand_right": ("kHandRightColor", "kHandRight"),
    "hand_left_depth": ("kHandLeftDepth",),
    "hand_right_depth": ("kHandRightDepth",),
    "hand_left_upper": ("kHandLeftUpperColor",),
    "hand_right_upper": ("kHandRightUpperColor",),
    "hand_left_lower": ("kHandLeftLowerColor",),
    "hand_right_lower": ("kHandRightLowerColor",),
    "hand_left_upper_depth": ("kHandLeftUpperDepth",),
    "hand_right_upper_depth": ("kHandRightUpperDepth",),
    "hand_left_lower_depth": ("kHandLeftLowerDepth",),
    "hand_right_lower_depth": ("kHandRightLowerDepth",),
}
EPOCH_2001_NS = 978_307_200 * 10**9
DEPTH_CAMERAS = {name for name in CAMERAS if name.endswith("depth")}
# The GDK reports every camera's distortion as OpenCV's eight (k1, k2, p1, p2, k3, k4, k5, k6). For the
# fisheyes those slots carry the Kannala-Brandt k1..k4 in positions 0, 1, 4 and 5, with p1 = p2 = 0.
FISHEYE_CAMERAS = {name for name in CAMERAS if "fisheye" in name}


def depth_bytes(width: int, height: int, mm: Sequence[int]) -> bytes:
    """Encode a depth map (uint16 millimeters, row-major) in Viam's ``image/vnd.viam.dep`` format."""
    data = array("H", mm)
    if sys.byteorder == "little":
        data.byteswap()
    return b"DEPTHMAP" + struct.pack(">QQ", width, height) + data.tobytes()


def _uint16(raw: bytes, big_endian: bool = False) -> array:
    data = array("H")
    data.frombytes(raw[: len(raw) - len(raw) % 2])
    if big_endian != (sys.byteorder == "big"):
        data.byteswap()
    return data


def _enum_name(v: Any) -> str:
    """'JPEG' from a pybind enum (str() gives 'Encoding.JPEG'), a plain string or a name attribute."""
    name = getattr(v, "name", None)
    if not isinstance(name, str):
        name = str(v)
    return name.rsplit(".", 1)[-1].upper()


def convert(img: Any, depth: bool, jpeg_quality: int = 85) -> Tuple[bytes, CameraMimeType]:
    """Turn an ``agibot_gdk`` Image into bytes and a Viam mime type."""
    encoding = _enum_name(gdk.get(img, "encoding", "UNCOMPRESSED"))
    fmt = _enum_name(gdk.get(img, "color_format", "RGB"))
    bit_depth = int(gdk.get(img, "bit_depth", 8) or 8)
    width = int(gdk.get(img, "width", 0))
    height = int(gdk.get(img, "height", 0))
    data = bytes(gdk.get(img, "data", b""))

    if encoding in ("JPEG", "JPG") and not depth:
        return data, CameraMimeType.JPEG
    if encoding == "PNG":
        if not depth:
            return data, CameraMimeType.PNG
        pil = Image.open(io.BytesIO(data))
        width, height = pil.size
        if pil.mode not in ("I;16", "I;16B", "I"):
            pil = pil.convert("I")
        return depth_bytes(width, height, [min(65535, max(0, int(v))) for v in pil.getdata()]), CameraMimeType.VIAM_RAW_DEPTH
    if encoding != "UNCOMPRESSED":
        raise ValueError(f"unsupported image encoding {encoding!r}")

    if depth:
        if bit_depth == 16:
            return depth_bytes(width, height, _uint16(data)), CameraMimeType.VIAM_RAW_DEPTH
        if bit_depth == 32:  # float meters
            meters = array("f")
            meters.frombytes(data[: len(data) - len(data) % 4])
            mm = [0 if v != v else min(65535, max(0, int(v * 1000))) for v in meters]
            return depth_bytes(width, height, mm), CameraMimeType.VIAM_RAW_DEPTH
        raise ValueError(f"unsupported depth bit depth {bit_depth}")

    if fmt in ("GRAY8", "GRAY", "MONO8"):
        pil = Image.frombytes("L", (width, height), data)
    elif fmt in ("RGB", "BGR"):
        pil = Image.frombytes("RGB", (width, height), data, "raw", fmt)
    else:
        raise ValueError(f"unsupported color format {fmt!r}")
    out = io.BytesIO()
    pil.save(out, format="JPEG", quality=jpeg_quality)
    return out.getvalue(), CameraMimeType.JPEG


# Config names that serve several GDK streams from one physical camera.
GROUPS: Dict[str, Tuple[str, ...]] = {
    "head": ("head_color", "head_depth"),  # the head RGB-D camera (RealSense)
    "head_stereo": ("head_stereo_left", "head_stereo_right"),  # the head stereo pair, color only
}


def _intrinsics(raw: Any) -> Optional[Tuple[float, float, float, float]]:
    vals = gdk.get(raw, "intrinsic")
    if vals is None or len(vals) < 4:
        return None
    fx, fy, cx, cy = (float(v) for v in list(vals)[:4])
    return (fx, fy, cx, cy) if fx > 0 and fy > 0 else None


def _distortion(raw: Any) -> Tuple[float, ...]:
    vals = [float(v) for v in list(gdk.get(raw, "distortion", None) or [])[:8]]
    return tuple(vals + [0.0] * (8 - len(vals)))


def distorted_coords(
    width: int, height: int, k: Tuple[float, float, float, float], dist: Sequence[float], fisheye: bool
) -> Tuple[np.ndarray, np.ndarray]:
    """For each pixel of an undistorted pinhole image with intrinsics ``k``, where it lies in the raw image.

    ``dist`` is the GDK's eight coefficients (OpenCV order). Fisheye lenses use the Kannala-Brandt model
    (OpenCV ``cv2.fisheye``) with k1..k4 from positions 0, 1, 4 and 5; the rest use OpenCV's rational model.
    """
    fx, fy, cx, cy = k
    u, v = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
    x, y = (u - cx) / fx, (v - cy) / fy
    r2 = x * x + y * y
    if fisheye:
        k1, k2, k3, k4 = dist[0], dist[1], dist[4], dist[5]
        r = np.sqrt(r2)
        th = np.arctan(r)
        t2 = th * th
        th_d = th * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))))
        scale = np.divide(th_d, r, out=np.ones_like(r), where=r > 1e-12)
        xd, yd = x * scale, y * scale
    else:
        k1, k2, p1, p2, k3, k4, k5, k6 = dist
        radial = (1 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1 + r2 * (k4 + r2 * (k5 + r2 * k6)))
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return xd * fx + cx, yd * fy + cy


class Undistorter:
    """Bilinear resampling of one camera's frames onto its undistorted pinhole image (same size and intrinsics).

    Pixels that fall outside the raw image are black.
    """

    # ponytail: numpy bilinear remap, about 0.12 s per 1920x1536 frame on an M-series Mac; cv2.remap if that matters.

    def __init__(self, width: int, height: int, k: Tuple[float, float, float, float], dist: Sequence[float], fisheye: bool):
        self.shape = (height, width)
        mx, my = distorted_coords(width, height, k, dist, fisheye)
        inside = (mx >= 0) & (mx <= width - 1) & (my >= 0) & (my <= height - 1)
        x0 = np.clip(np.floor(mx), 0, width - 2).astype(np.intp)
        y0 = np.clip(np.floor(my), 0, height - 2).astype(np.intp)
        ax = np.clip(mx - x0, 0, 1).astype(np.float32)
        ay = np.clip(my - y0, 0, 1).astype(np.float32)
        self.i00 = (y0 * width + x0).ravel()
        self.weights = [(w * inside).ravel()[:, None] for w in ((1 - ax) * (1 - ay), ax * (1 - ay), (1 - ax) * ay, ax * ay)]
        self.offsets = (0, 1, width, width + 1)

    def __call__(self, pixels: np.ndarray) -> np.ndarray:
        h, w = self.shape
        flat = pixels.reshape(h * w, -1).astype(np.float32)
        out = sum(flat[self.i00 + o] * wt for o, wt in zip(self.offsets, self.weights))
        return np.clip(out + 0.5, 0, 255).astype(np.uint8).reshape(pixels.shape)


def _depth_mm(img: Any) -> np.ndarray:
    w, h = int(gdk.get(img, "width", 0)), int(gdk.get(img, "height", 0))
    data = bytes(gdk.get(img, "data", b""))
    return np.frombuffer(data[: w * h * 2], dtype="<u2").reshape(h, w)


def _rgb(img: Any) -> np.ndarray:
    encoding = _enum_name(gdk.get(img, "encoding", "UNCOMPRESSED"))
    data = bytes(gdk.get(img, "data", b""))
    if encoding in ("JPEG", "JPG", "PNG"):
        return np.asarray(Image.open(io.BytesIO(data)).convert("RGB"))
    w, h = int(gdk.get(img, "width", 0)), int(gdk.get(img, "height", 0))
    rgb = np.frombuffer(data[: w * h * 3], dtype=np.uint8).reshape(h, w, 3)
    return rgb[..., ::-1] if _enum_name(gdk.get(img, "color_format", "RGB")) == "BGR" else rgb


def rgbd_pcd(
    depth: np.ndarray,
    depth_k: Tuple[float, float, float, float],
    rgb: Optional[np.ndarray] = None,
    color_k: Optional[Tuple[float, float, float, float]] = None,
    stride: int = 1,
    max_m: float = 10.0,
) -> bytes:
    """Binary PCD (meters, camera frame: x right, y down, z forward) from a depth map in millimeters.

    With a color image and its intrinsics, each point takes the color of the pixel it projects to,
    treating the color and depth cameras as co-located (a RealSense's are about 15 mm apart).
    """
    fx, fy, cx, cy = depth_k
    d = depth[::stride, ::stride].astype(np.float32) / 1000.0
    v, u = np.mgrid[0 : depth.shape[0] : stride, 0 : depth.shape[1] : stride].astype(np.float32)
    keep = (d > 0) & (d <= max_m)
    z = d[keep]
    x = (u[keep] - cx) * z / fx
    y = (v[keep] - cy) * z / fy
    pts = np.stack([x, y, z], axis=1).astype("<f4")
    fields, sizes, types, counts = "x y z", "4 4 4", "F F F", "1 1 1"
    body = pts.tobytes()
    if rgb is not None and color_k is not None and len(pts):
        cfx, cfy, ccx, ccy = color_k
        cu = np.clip(np.round(x * cfx / z + ccx).astype(np.int64), 0, rgb.shape[1] - 1)
        cv = np.clip(np.round(y * cfy / z + ccy).astype(np.int64), 0, rgb.shape[0] - 1)
        c = rgb[cv, cu].astype(np.uint32)
        packed = ((c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]).astype("<u4")
        rec = np.zeros(len(pts), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        rec["x"], rec["y"], rec["z"], rec["rgb"] = pts[:, 0], pts[:, 1], pts[:, 2], packed
        fields, sizes, types, counts = "x y z rgb", "4 4 4 4", "F F F U", "1 1 1 1"
        body = rec.tobytes()
    header = (
        "VERSION .7\n"
        f"FIELDS {fields}\nSIZE {sizes}\nTYPE {types}\nCOUNT {counts}\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n"
    )
    return header.encode() + body


class G2Camera(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-camera"

    def __init__(self, name: str):
        super().__init__(name)
        self.camera = "head"
        self.timeout_ms = 1000.0
        self.jpeg_quality = 85
        self.pcd_stride = 2
        self.max_depth_m = 10.0
        self.undistort = False
        self._intrinsics: Dict[str, Optional[Tuple[float, float, float, float]]] = {}
        self._distortion: Dict[str, Tuple[float, ...]] = {}
        self._undistorters: Dict[str, Undistorter] = {}

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        cam = attrs.get("camera", "head")
        if cam not in CAMERAS and cam not in GROUPS:
            raise ValueError(f"camera must be one of {sorted(GROUPS) + sorted(CAMERAS)}, got {cam!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.camera = str(attrs.get("camera", "head"))
        self.timeout_ms = float(attrs.get("timeout_ms", 1000.0))
        self.jpeg_quality = int(attrs.get("jpeg_quality", 85))
        self.pcd_stride = max(1, int(attrs.get("pcd_stride", 2)))
        self.max_depth_m = float(attrs.get("max_depth_m", 10.0))
        self.undistort = bool(attrs.get("undistort", False))
        self._intrinsics = {}
        self._distortion = {}
        self._undistorters = {}

    @property
    def streams(self) -> Tuple[str, ...]:
        return GROUPS.get(self.camera, (self.camera,))

    @property
    def depth_stream(self) -> Optional[str]:
        return next((s for s in self.streams if s in DEPTH_CAMERAS), None)

    @property
    def color_stream(self) -> Optional[str]:
        return next((s for s in self.streams if s not in DEPTH_CAMERAS), None)

    @property
    def depth(self) -> bool:
        return self.streams == (self.depth_stream,)

    def _type(self, stream: Optional[str] = None) -> Any:
        members = CAMERAS[stream or self.streams[0]]
        types = gdk.sdk().CameraType
        for m in members:
            if hasattr(types, m):
                return getattr(types, m)
        return gdk.enum("CameraType", members[0])  # raises with the valid names

    async def _latest(self, stream: Optional[str] = None) -> Any:
        stream = stream or self.streams[0]
        img = await gdk.call("Camera", "get_latest_image", self._type(stream), self.timeout_ms)
        if img is None:
            raise TimeoutError(f"no image from {stream} within {self.timeout_ms:.0f} ms")
        return img

    async def _k(self, stream: str) -> Optional[Tuple[float, float, float, float]]:
        # Only good intrinsics are kept: right after the GDK starts it can answer with none, and
        # caching that would leave the camera without a point cloud until it is reconfigured.
        if self._intrinsics.get(stream) is None:
            try:
                raw = await gdk.call("Camera", "get_camera_intrinsic", self._type(stream))
            except Exception as e:  # noqa: BLE001 - intrinsics are best effort
                LOGGER.debug("intrinsics for %s: %s", stream, e)
                return None
            self._intrinsics[stream] = _intrinsics(raw)
            self._distortion[stream] = _distortion(raw)
        return self._intrinsics[stream]

    async def _undistorter(self, stream: str, width: int, height: int) -> Undistorter:
        u = self._undistorters.get(stream)
        if u is None or u.shape != (height, width):
            k = await self._k(stream)
            if k is None:
                raise RuntimeError(f"the GDK gave no intrinsics for {stream}, so it cannot be undistorted")
            dist = self._distortion[stream]
            u = await gdk.run(lambda: Undistorter(width, height, k, dist, stream in FISHEYE_CAMERAS))
            self._undistorters[stream] = u
        return u

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        wanted = [s for s in self.streams if not filter_source_names or s in filter_source_names]
        raws = await asyncio.gather(*(self._latest(s) for s in wanted))
        images = []
        for stream, img in zip(wanted, raws):
            data, mime = await gdk.run(lambda img=img, stream=stream: convert(img, stream in DEPTH_CAMERAS, self.jpeg_quality))
            if self.undistort and stream not in DEPTH_CAMERAS:
                data, mime = await self._undistort(stream, data), CameraMimeType.JPEG
            images.append(NamedImage(stream, data, mime))
        meta = ResponseMetadata()
        ts = max((int(gdk.get(img, "timestamp_ns", 0) or 0) for img in raws), default=0)
        if ts > EPOCH_2001_NS:  # the GDK stamps frames with a monotonic clock; that is not a capture time
            meta.captured_at.FromNanoseconds(ts)
        return images, meta

    async def _undistort(self, stream: str, encoded: bytes) -> bytes:
        """Undistort one encoded color frame; the result is a JPEG of the same size."""
        pil = Image.open(io.BytesIO(encoded))  # reads only the header; decoding happens in work()
        u = await self._undistorter(stream, pil.width, pil.height)

        def work() -> bytes:
            pixels = np.asarray(pil.convert("L" if pil.mode == "L" else "RGB"))
            out = io.BytesIO()
            Image.fromarray(u(pixels)).save(out, format="JPEG", quality=self.jpeg_quality)
            return out.getvalue()

        return await gdk.run(work)

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        depth_stream = self.depth_stream
        if depth_stream is None:
            raise NotImplementedError(f"{self.camera} has no depth stream; use a depth camera such as 'head'")
        depth_k = await self._k(depth_stream)
        if depth_k is None:
            raise RuntimeError(f"the GDK gave no intrinsics for {depth_stream}")
        color_stream = self.color_stream
        depth_img, color_img = await asyncio.gather(
            self._latest(depth_stream), self._latest(color_stream) if color_stream else asyncio.sleep(0, None)
        )
        color_k = await self._k(color_stream) if color_stream else None

        def work() -> bytes:
            rgb = _rgb(color_img) if color_img is not None and color_k is not None else None
            return rgbd_pcd(_depth_mm(depth_img), depth_k, rgb, color_k, self.pcd_stride, self.max_depth_m)

        return await gdk.run(work), CameraMimeType.PCD

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        depth_stream = self.depth_stream
        props = Camera.Properties(
            supports_pcd=depth_stream is not None,
            mime_types=[CameraMimeType.VIAM_RAW_DEPTH if s in DEPTH_CAMERAS else CameraMimeType.JPEG for s in self.streams],
        )
        main = depth_stream or self.streams[0]
        try:
            shape = await gdk.call("Camera", "get_image_shape", self._type(main))
            fps = await gdk.call("Camera", "get_image_fps", self._type(main))
            k = await self._k(main)
            if shape:
                ip = IntrinsicParameters(width_px=int(shape[0]), height_px=int(shape[1]))
                if k:
                    ip.focal_x_px, ip.focal_y_px, ip.center_x_px, ip.center_y_px = k
                props.intrinsic_parameters.CopyFrom(ip)
            if fps:
                props.frame_rate = float(fps)
        except Exception as e:  # noqa: BLE001 - properties are best effort
            LOGGER.debug("camera properties: %s", e)
        return props

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "latency":
            stats = await gdk.call("Camera", "get_image_latency", self._type(), float(command.get("window_sec", 1.0)))  # type: ignore[arg-type]
            return {"max_latency_ms": gdk.get(stats, "max_latency_ms"), "avg_latency_ms": gdk.get(stats, "avg_latency_ms")}
        if cmd == "info":
            out = {}
            for stream in self.streams:
                shape = await gdk.call("Camera", "get_image_shape", self._type(stream))
                fps = await gdk.call("Camera", "get_image_fps", self._type(stream))
                out[stream] = {
                    "width": shape[0] if shape else None,
                    "height": shape[1] if shape else None,
                    "fps": fps,
                    "intrinsics": await self._k(stream),
                }
            return {"camera": self.camera, "streams": out}
        if cmd == "probe":
            # Try every CameraType the GDK knows; report which deliver frames.
            timeout_ms = float(command.get("timeout_ms", 500))  # type: ignore[arg-type]
            types = gdk.sdk().CameraType
            out: Dict[str, Any] = {}
            for name in sorted(m for m in dir(types) if m.startswith("k") and m != "kCameraUnknown"):
                try:
                    img = await gdk.call("Camera", "get_latest_image", getattr(types, name), timeout_ms)
                except Exception as e:  # noqa: BLE001 - report and keep probing
                    out[name] = {"error": str(e)}
                    continue
                if img is None:
                    out[name] = None
                    continue
                info = {f: str(gdk.get(img, f)) for f in ("encoding", "color_format", "bit_depth", "width", "height")}
                try:
                    info["intrinsic"] = gdk.to_plain(await gdk.call("Camera", "get_camera_intrinsic", getattr(types, name)))
                except Exception as e:  # noqa: BLE001
                    info["intrinsic_error"] = str(e)
                out[name] = info
            return out
        if cmd == "frame_info":
            fields = ("encoding", "color_format", "bit_depth", "width", "height", "timestamp_ns")
            frames = {}
            for stream in self.streams:
                img = await self._latest(stream)
                frames[stream] = {f: str(gdk.get(img, f)) for f in fields}
                frames[stream]["data_bytes"] = len(bytes(gdk.get(img, "data", b"")))
            return frames
        raise NotImplementedError(f"unknown command {cmd!r}; supported: latency, info, frame_info, probe")
