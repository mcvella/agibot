"""The G2's face screen: turn text, an image or a set of images into a looping video and play it.

The face screen is not on the G2's main computer. AgiBot's interaction computer (the "speech box",
10.42.0.111 inside the robot) drives it with ``mpv``, which keeps an IPC socket at ``/tmp/mpv-socket``.
AgiBot's own ``Interaction.play_video`` ends up asking that same mpv to load a file. This model runs on
the speech box (its own Viam part), renders videos with Pillow and ffmpeg there, and tells mpv to loop
them.
"""

import asyncio
import base64
import binascii
import hashlib
import io
import json
import math
import os
import re
import shutil
import socket
import subprocess
import threading
import time
from typing import Any, Callable, ClassVar, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageFont
from typing_extensions import Self
from viam.components.generic import Generic
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes

LOGGER = getLogger(__name__)

# The panel is 1200x2670, mounted sideways; X and AgiBot's own videos use it as 2670x1200.
WIDTH, HEIGHT = 2670, 1200
MPV_SOCKET = os.environ.get("AGIBOT_FACE_MPV_SOCKET", "/tmp/mpv-socket")
BOOT_VIDEO = "/dev/shm/boot_video.mp4"  # AgiBot's own face
STILL_FPS = 5  # stills and slideshows don't move, so a low frame rate keeps rendering quick
MOTION_FPS = 25
# Moving videos are rendered at half size (mpv scales them to the screen): a quarter of the pixels to
# draw and encode, which keeps the speech box's renders to seconds, not minutes.
MOTION_SCALE = 0.5
SCROLL_SPEED = 1000.0  # screen pixels per second
KEEP_VIDEOS = 5  # rendered videos kept on disk, newest first

# AgiBot's software shows its own videos on the same player: charging, low power, listening, speaking and so on,
# then falls back to its idle face. When it falls back to one of these, the face chosen here goes back up.
AGIBOT_IDLE = ("default.mp4", "idle.mp4", "boot_video.mp4")
KEPT_FILE = "kept.json"  # the face to keep, so it comes back after a restart too
WATCH_RETRY_S = 2.0  # how soon to reconnect to the player when it goes away
MAX_RESTORES = 5  # if AgiBot puts its face back this often in a minute, stop fighting it for a while
RESTORE_WINDOW_S = 60.0
RESTORE_PAUSE_S = 300.0

BOLD_FONTS = [
    "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
]
CJK_FONTS = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/opentype/noto/NotoSerifCJK-Bold.ttc",
]


def _size(scale: float) -> Tuple[int, int]:
    """Frame size at a scale of the screen, rounded to even numbers as H.264 (yuv420p) needs."""
    return int(WIDTH * scale) // 2 * 2, int(HEIGHT * scale) // 2 * 2


def _video_dir() -> str:
    d = os.path.join(os.environ.get("VIAM_MODULE_DATA") or "/tmp", "face")
    os.makedirs(d, exist_ok=True)
    return d


# ---------------------------------------------------------------- inputs


def decode_bytes(data: Any, what: str) -> bytes:
    """Bytes from a base64 string (a data URL is fine too)."""
    if isinstance(data, (bytes, bytearray)):
        return bytes(data)
    if not isinstance(data, str) or not data:
        raise ValueError(f"{what} must be a base64 string")
    if data.startswith("data:"):
        data = data.split(",", 1)[-1]
    try:
        return base64.b64decode(data, validate=False)
    except (binascii.Error, ValueError) as e:
        raise ValueError(f"{what} is not valid base64: {e}") from e


def decode_image(data: Any, what: str = "image") -> Image.Image:
    try:
        img = Image.open(io.BytesIO(decode_bytes(data, what)))
        img.load()
    except ValueError:
        raise
    except Exception as e:  # noqa: BLE001 - Pillow raises many kinds
        raise ValueError(f"{what} is not an image Pillow can read: {e}") from e
    return img


def parse_color(value: Any, default: Tuple[int, int, int]) -> Tuple[int, int, int]:
    if value is None:
        return default
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return tuple(int(v) for v in value)  # type: ignore[return-value]
    try:
        return ImageColor.getrgb(str(value))[:3]
    except ValueError as e:
        raise ValueError(f"unknown color {value!r}: use a name like white or a hex value like #00ff88") from e


# ---------------------------------------------------------------- frames


def fit_image(img: Image.Image, background: Tuple[int, int, int] = (0, 0, 0)) -> Image.Image:
    """The image scaled to fit the screen, centered, with background bars."""
    img = img.convert("RGBA")
    scale = min(WIDTH / img.width, HEIGHT / img.height)
    size = (max(1, round(img.width * scale)), max(1, round(img.height * scale)))
    img = img.resize(size, Image.LANCZOS)
    out = Image.new("RGB", (WIDTH, HEIGHT), background)
    out.paste(img, ((WIDTH - size[0]) // 2, (HEIGHT - size[1]) // 2), img)
    return out


def _font_path(text: str) -> Optional[str]:
    wide = any(ord(ch) >= 0x2E80 for ch in text)
    for path in (CJK_FONTS + BOLD_FONTS) if wide else (BOLD_FONTS + CJK_FONTS):
        if os.path.exists(path):
            return path
    return None


def _font(path: Optional[str], size: int) -> ImageFont.ImageFont:
    if path:
        return ImageFont.truetype(path, size)
    try:
        return ImageFont.load_default(size=size)  # Pillow 10.1+
    except TypeError:
        return ImageFont.load_default()


def _wrap(draw: ImageDraw.ImageDraw, text: str, font: Any, width: int) -> List[str]:
    lines: List[str] = []
    for para in text.split("\n"):
        words = para.split(" ") if " " in para else list(para) if any(ord(c) >= 0x2E80 for c in para) else [para]
        sep = " " if " " in para else ""
        line = ""
        for w in words:
            trial = f"{line}{sep}{w}" if line else w
            if draw.textlength(trial, font=font) <= width or not line:
                line = trial
            else:
                lines.append(line)
                line = w
        lines.append(line)
    return lines


def layout_text(text: str, max_lines: int = 3) -> Optional[Tuple[Optional[str], int, List[str]]]:
    """The biggest font size (and lines) that fits the text on screen, or None if it needs to scroll."""
    path = _font_path(text)
    probe = ImageDraw.Draw(Image.new("RGB", (1, 1)))
    margin_w, margin_h = WIDTH * 0.9, HEIGHT * 0.85
    for size in range(520, 139, -20):
        font = _font(path, size)
        lines = _wrap(probe, text, font, int(margin_w))
        if len(lines) > max_lines:
            continue
        widest = max(probe.textlength(line, font=font) for line in lines)
        if widest <= margin_w and len(lines) * size * 1.2 <= margin_h:
            return path, size, lines
    return None


def text_frame(path: Optional[str], size: int, lines: List[str], color, background) -> Image.Image:
    img = Image.new("RGB", (WIDTH, HEIGHT), background)
    draw = ImageDraw.Draw(img)
    font = _font(path, size)
    step = size * 1.2
    top = (HEIGHT - step * len(lines)) / 2 + step / 2
    for i, line in enumerate(lines):
        draw.text((WIDTH / 2, top + i * step), line, font=font, fill=color, anchor="mm")
    return img


def text_strip(text: str, color, background, size: int = 560, scale: float = 1.0) -> Image.Image:
    """One line of text on a strip as tall as the screen (times scale), for scrolling."""
    path = _font_path(text)
    font = _font(path, int(size * scale))
    width, height = _size(scale)
    line = " ".join(text.split())
    probe = ImageDraw.Draw(Image.new("RGB", (1, 1)))
    w = int(math.ceil(probe.textlength(line, font=font)))
    img = Image.new("RGB", (w + width, height), background)  # a screen of blank after the text
    ImageDraw.Draw(img).text((0, height / 2), line, font=font, fill=color, anchor="lm")
    return img


def scroll_frames(strip: Image.Image, speed: float, fps: int, scale: float = 1.0) -> Iterable[Any]:
    """Frames that scroll the strip right to left, entering from the right edge, as a seamless loop.

    speed is in screen pixels per second; scale is the strip's size relative to the screen.
    """
    width = _size(scale)[0]
    speed *= scale
    # The strip is text then one screen of blank, so wrapping it around joins up.
    period = strip.width
    n = max(1, round(period / speed * fps))
    pixels = np.asarray(strip.convert("RGB"))
    doubled = np.concatenate([pixels, pixels], axis=1)  # numpy slicing is much faster than Image.crop
    for k in range(n):
        x = int(round(k * period / n))
        # start with the text just off the right edge: offset by the blank screen
        x = (x + period - width) % period
        yield doubled[:, x : x + width]


# Viam logo (viewBox 0 0 294.07 57.16), one path per letter: V, M, I, A
LOGO_PATHS = [
    "M42.69,28.8L21.27,0H0L42.69,57.16,85.39,0h-21.13l-21.56,28.8Z",
    "M293.78,0h-22.43l-23.73,28.94L224.03,0h-22.58V57.16h16.93V20.84l29.23,36.32,29.38-36.32V57.16h17.08V0h-.29Z",
    "M107,0h-17.08V57.16h17.08V0Z",
    "M111.53,57.16h21.13l21.56-28.8,21.42,28.8h21.27L154.22,0l-42.69,57.16Z",
]
LOGO_ORDER = [0, 2, 3, 1]  # V I A M, left to right


def _parse_path(d: str) -> List[Tuple[float, float]]:
    toks = re.findall(r"[A-Za-z]|-?\d*\.?\d+", d)
    pts: List[Tuple[float, float]] = []
    x = y = 0.0
    cmd = ""
    i = 0
    while i < len(toks):
        t = toks[i]
        if t.isalpha():
            cmd = t
            i += 1
            if cmd in "Zz":
                continue
            t = toks[i]
        v = float(t)
        if cmd in "ML":
            x, y = v, float(toks[i + 1])
            i += 2
        elif cmd in "ml":
            x, y = x + v, y + float(toks[i + 1])
            i += 2
        elif cmd == "H":
            x, i = v, i + 1
        elif cmd == "h":
            x, i = x + v, i + 1
        elif cmd == "V":
            y, i = v, i + 1
        elif cmd == "v":
            y, i = y + v, i + 1
        pts.append((x, y))
        cmd = {"M": "L", "m": "l"}.get(cmd, cmd)
    return pts


def logo_frames(dance: float = 5.0, scroll: float = 5.0, fps: int = MOTION_FPS, scale: float = 1.0) -> Iterable[Image.Image]:
    """The Viam logo: its letters dance, then it scrolls off to the left and back in from the right."""
    letters = [_parse_path(p) for p in LOGO_PATHS]
    px_per_unit = 5.6  # logo units to screen pixels
    logo_h = 57.16 * px_per_unit
    floor = (HEIGHT - logo_h) / 2 + 40 + logo_h
    span = WIDTH + 294.07 * px_per_unit * 1.15 + 200
    ss = 2 * scale  # drawn at twice the output size, for smooth edges

    def ease(x: float) -> float:
        x = min(1.0, max(0.0, x))
        return x * x * (3 - 2 * x)

    def frame(t: float, amp: float, xoff: float) -> Image.Image:
        img = Image.new("RGB", (int(WIDTH * ss), int(HEIGHT * ss)), (0, 0, 0))
        dr = ImageDraw.Draw(img)
        beat = t * 2.0  # 120 bpm
        for rank, li in enumerate(LOGO_ORDER):
            pts = letters[li]
            xs = [p[0] for p in pts]
            cx = (min(xs) + max(xs)) / 2
            hop = abs(math.sin(beat * math.pi + rank * math.pi / 2)) * amp
            land = max(0.0, 1 - hop * 4) * amp
            sy = 1 - 0.18 * land + 0.06 * hop
            sx = 1 + 0.10 * land - 0.03 * hop
            ang = amp * 0.08 * math.sin(beat * math.pi / 2 + rank * 1.3)
            ca, sa = math.cos(ang), math.sin(ang)
            bx = xoff + WIDTH / 2 + (cx - 147.0) * px_per_unit * 1.15
            lift = hop * 150
            poly = []
            for px, py in pts:
                dx, dy = (px - cx) * px_per_unit * sx, (py - 57.16) * px_per_unit * sy
                rx, ry = dx * ca - dy * sa, dx * sa + dy * ca
                poly.append(((bx + rx) * ss, (floor + ry - lift) * ss))
            sw = (max(xs) - min(xs)) * px_per_unit * (0.55 - 0.25 * hop)
            g = int(70 - 40 * hop)
            dr.ellipse([(bx - sw / 2) * ss, (floor + 28) * ss, (bx + sw / 2) * ss, (floor + 52) * ss], fill=(g, g, g))
            dr.polygon(poly, fill=(255, 255, 255))
        return img.resize(_size(scale), Image.LANCZOS)

    for k in range(int((dance + scroll) * fps)):
        t = k / fps
        if t < dance:
            yield frame(t, ease(t / 0.4) * ease((dance - t) / 0.5), 0.0)
        else:
            xoff = -(t - dance) / scroll * span
            if xoff < -span / 2:
                xoff += span
            yield frame(t, 0.0, xoff)


# ---------------------------------------------------------------- encoding and playback


def encode(frames: Iterable[Any], fps: int, path: str, scale: float = 1.0) -> str:
    """Write the frames (Pillow images or HxWx3 uint8 arrays) to an H.264 mp4 that mpv plays."""
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("ffmpeg is not installed on this computer")
    width, height = _size(scale)
    tmp = path + ".part.mp4"
    cmd = [
        ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
        "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset", "superfast", "-crf", "20",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", tmp,
    ]  # fmt: skip
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    count = 0
    try:
        for f in frames:
            if isinstance(f, Image.Image):
                if f.size != (width, height):
                    f = f.resize((width, height))
                data = f.convert("RGB").tobytes()
            else:
                data = np.ascontiguousarray(f, dtype=np.uint8).tobytes()
            proc.stdin.write(data)  # type: ignore[union-attr]
            count += 1
        proc.stdin.close()  # type: ignore[union-attr]
    except BrokenPipeError:
        pass
    err = proc.stderr.read().decode(errors="replace") if proc.stderr else ""  # type: ignore[union-attr]
    if proc.wait() != 0 or count == 0:
        raise RuntimeError(f"ffmpeg failed: {err.strip() or 'no frames'}")
    os.replace(tmp, path)
    return path


def hold(frame: Image.Image, seconds: float, fps: int = STILL_FPS) -> Iterable[Image.Image]:
    for _ in range(max(1, round(seconds * fps))):
        yield frame


class Mpv:
    """mpv's JSON IPC: one request at a time, each on its own connection."""

    def __init__(self, path: str = MPV_SOCKET):
        self.path = path
        self._lock = threading.Lock()

    def command(self, *args: Any, timeout: float = 3.0) -> Any:
        with self._lock:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.settimeout(timeout)
            try:
                s.connect(self.path)
            except OSError as e:
                raise RuntimeError(
                    f"can't reach the face screen's player at {self.path} ({e}); "
                    "this model must run on the G2's speech box, which drives the face screen"
                ) from e
            try:
                s.sendall((json.dumps({"command": list(args), "request_id": 1}) + "\n").encode())
                buf = b""
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    chunk = s.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:
                            msg = json.loads(line)
                        except ValueError:
                            continue
                        if msg.get("request_id") == 1:  # skip mpv's events
                            if msg.get("error") not in (None, "success"):
                                raise RuntimeError(f"mpv {args[0]}: {msg.get('error')}")
                            return msg.get("data")
                raise RuntimeError(f"mpv did not answer {args[0]}")
            finally:
                s.close()

    def play(self, path: str) -> None:
        self.command("loadfile", path, "replace")
        self.command("set_property", "loop-file", "inf")

    def watch(self, on_path: Callable[[Any], None], stop: threading.Event) -> None:
        """Call on_path with the player's file each time it changes, until stop is set.

        One connection that mpv tells about changes (observe_property), rather than asking over and over: mpv logs
        every connection, and its log already grows by megabytes a day. It reconnects when the player restarts.
        """
        while not stop.is_set():
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.settimeout(1.0)
            try:
                s.connect(self.path)
                s.sendall((json.dumps({"command": ["observe_property", 1, "path"], "request_id": 2}) + "\n").encode())
                buf = b""
                while not stop.is_set():
                    try:
                        chunk = s.recv(65536)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break  # the player went away
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:
                            msg = json.loads(line)
                        except ValueError:
                            continue
                        if msg.get("event") == "property-change" and msg.get("name") == "path":
                            try:
                                on_path(msg.get("data"))
                            except Exception as e:  # noqa: BLE001 - keep watching whatever one change did
                                LOGGER.warning("face screen: handling a change of the player's file failed: %s", e)
            except OSError:
                pass
            finally:
                s.close()
            stop.wait(WATCH_RETRY_S)

    def status(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        for prop in ("path", "time-pos", "duration", "loop-file"):
            try:
                out[prop.replace("-", "_")] = self.command("get_property", prop)
            except RuntimeError:
                out[prop.replace("-", "_")] = None
        return out


# ---------------------------------------------------------------- the model


class G2Face(Generic, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-face"

    def __init__(self, name: str, mpv: Optional[Mpv] = None):
        super().__init__(name)
        self.mpv = mpv or Mpv()
        self._render_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._play_lock = threading.Lock()  # a show and a restore never interleave
        self._generation = 0  # bumped by every show; a background render only plays if still current
        self._rendering: Optional[str] = None  # what a background render is making, for status
        self._kept: Optional[str] = self._load_kept()  # the face to put back when AgiBot shows its own
        self._restores: List[float] = []
        self._paused_until = 0.0
        self._stop = threading.Event()
        # The watcher reads self.mpv on each connection, so a player swapped in later is picked up.
        self._watcher = threading.Thread(target=lambda: self.mpv.watch(self._on_player_path, self._stop), name="face-keep", daemon=True)
        self._watcher.start()

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        f = cls(config.name)
        f.reconfigure(config, dependencies)
        return f

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        pass

    async def close(self):
        self._stop.set()

    # Rendering -------------------------------------------------------

    @staticmethod
    def _path(key: Dict[str, Any]) -> str:
        digest = hashlib.sha1(json.dumps(key, sort_keys=True, default=str).encode()).hexdigest()[:16]
        return os.path.join(_video_dir(), f"face-{digest}.mp4")

    def _render(self, key: Dict[str, Any], fps: int, frames: Iterable[Any], scale: float = 1.0) -> str:
        path = self._path(key)
        with self._render_lock:
            if os.path.exists(path):
                os.utime(path)
            else:
                encode(frames, fps, path, scale)
            self._prune(keep=path)
        return path

    def _prune(self, keep: str) -> None:
        d = os.path.dirname(keep)
        videos = sorted(
            (os.path.join(d, n) for n in os.listdir(d) if n.startswith("face-") and n.endswith(".mp4")),
            key=os.path.getmtime,
            reverse=True,
        )
        for old in videos[KEEP_VIDEOS:]:
            if old not in (keep, self._kept):
                try:
                    os.remove(old)
                except OSError:
                    pass

    def render_images(self, images: Sequence[Any], seconds: float, background) -> str:
        if not images:
            raise ValueError("images is empty")
        raw = [decode_bytes(img, f"images[{i}]") for i, img in enumerate(images)]
        # Decode everything first so a bad image fails before rendering starts.
        for i, r in enumerate(raw):
            decode_image(r, f"images[{i}]")
        key = {"images": [hashlib.sha1(r).hexdigest() for r in raw], "seconds": seconds, "background": background}

        def frames() -> Iterable[Image.Image]:
            for i, r in enumerate(raw):
                yield from hold(fit_image(decode_image(r, f"images[{i}]"), background), seconds)

        return self._render(key, STILL_FPS, frames())

    def save_video(self, data: Any) -> str:
        raw = decode_bytes(data, "video")
        path = os.path.join(_video_dir(), f"face-{hashlib.sha1(raw).hexdigest()[:16]}.mp4")
        with open(path, "wb") as f:
            f.write(raw)
        self._prune(keep=path)
        return path

    # Playback --------------------------------------------------------

    def _bump(self) -> int:
        with self._state_lock:
            self._generation += 1
            return self._generation

    def _play(self, path: str, kind: str, keep: bool = True) -> Dict[str, Any]:
        with self._play_lock:
            self._bump()
            self.mpv.play(path)
            if kind == "reset":
                self._set_kept(None)  # AgiBot's own face, and its software decides from here
            elif keep:
                self._set_kept(path)
        LOGGER.info("face screen now shows %s (%s)", path, kind)
        return {"playing": path, "kind": kind}

    def _play_moving(self, key: Dict[str, Any], kind: str, frames: Callable[[], Iterable[Any]], keep: bool = True) -> Dict[str, Any]:
        """Moving videos take a while to render: play at once if already made, else render in the background."""
        path = self._path(key)
        if os.path.exists(path):
            os.utime(path)
            return self._play(path, kind, keep)
        gen = self._bump()
        with self._state_lock:
            self._rendering = kind

        def work() -> None:
            try:
                self._render(key, MOTION_FPS, frames(), MOTION_SCALE)
                with self._play_lock:
                    with self._state_lock:
                        current = gen == self._generation
                    if current:  # nothing else was shown meanwhile
                        self.mpv.play(path)
                        if keep:
                            self._set_kept(path)
                if current:
                    LOGGER.info("face screen now shows %s (%s)", path, kind)
            except Exception as e:  # noqa: BLE001 - only the log can report it now
                LOGGER.error("could not render the face screen's %s: %s", kind, e)
            finally:
                with self._state_lock:
                    if gen == self._generation:
                        self._rendering = None

        threading.Thread(target=work, name=f"face-{kind}", daemon=True).start()
        LOGGER.info("rendering the face screen's %s; it plays when done", kind)
        return {"rendering": True, "kind": kind, "file": path}

    # Keeping the chosen face -------------------------------------------

    @staticmethod
    def _kept_path() -> str:
        return os.path.join(_video_dir(), KEPT_FILE)

    def _load_kept(self) -> Optional[str]:
        try:
            with open(self._kept_path()) as f:
                path = json.load(f).get("file")
        except (OSError, ValueError, AttributeError):
            return None
        return path if isinstance(path, str) and os.path.isfile(path) else None

    def _set_kept(self, path: Optional[str]) -> None:
        with self._state_lock:
            self._kept = path
            self._restores = []
            self._paused_until = 0.0
        try:
            if path is None:
                if os.path.exists(self._kept_path()):
                    os.remove(self._kept_path())
            else:
                tmp = self._kept_path() + ".tmp"
                with open(tmp, "w") as f:
                    json.dump({"file": path}, f)
                os.replace(tmp, self._kept_path())
        except OSError as e:
            LOGGER.warning("could not save the face to keep (%s); it is kept until the module restarts", e)

    def _on_player_path(self, now: Any) -> None:
        """The player's file changed. If AgiBot's software went back to its idle face, put the kept face back."""
        if not isinstance(now, str) or os.path.basename(now) not in AGIBOT_IDLE:
            return  # ours, a one-off, or one of AgiBot's states (charging, listening ...): leave it
        with self._play_lock:
            with self._state_lock:
                kept, rendering, paused_until = self._kept, self._rendering, self._paused_until
            if not kept or rendering or now == kept:
                return
            t = time.monotonic()
            if t < paused_until:
                return
            if not os.path.isfile(kept):
                LOGGER.warning("the face to keep, %s, is gone; leaving AgiBot's face up", kept)
                self._set_kept(None)
                return
            with self._state_lock:
                self._restores = [r for r in self._restores if t - r < RESTORE_WINDOW_S] + [t]
                fighting = len(self._restores) > MAX_RESTORES
                if fighting:
                    self._paused_until = t + RESTORE_PAUSE_S
                    self._restores = []
            if fighting:
                LOGGER.warning(
                    "AgiBot's software keeps putting its own face back (%d times in %.0f s); leaving it for %.0f s before keeping %s again",
                    MAX_RESTORES + 1,
                    RESTORE_WINDOW_S,
                    RESTORE_PAUSE_S,
                    kept,
                )
                return
            try:
                self.mpv.play(kept)
            except RuntimeError as e:
                LOGGER.warning("could not put the face back: %s", e)
                return
        LOGGER.info("AgiBot's software showed its own face (%s); showing %s again", now, kept)

    # DoCommand -------------------------------------------------------

    def _show(self, cmd: Mapping[str, Any]) -> Dict[str, Any]:
        background = parse_color(cmd.get("background"), (0, 0, 0))
        keep = bool(cmd.get("keep", True))
        seconds = float(cmd.get("seconds_per_image", 3))
        if seconds <= 0:
            raise ValueError("seconds_per_image must be more than 0")
        if "text" in cmd:
            text = str(cmd["text"]).strip()
            if not text:
                raise ValueError("text is empty")
            color = parse_color(cmd.get("color"), (255, 255, 255))
            key = {"text": text, "color": color, "background": background}
            laid = layout_text(text)
            if laid is not None:
                font, size, lines = laid
                frame = text_frame(font, size, lines, color, background)
                return self._play(self._render(key, STILL_FPS, hold(frame, 2.0)), "text", keep)

            def scrolling() -> Iterable[Any]:
                strip = text_strip(text, color, background, scale=MOTION_SCALE)
                return scroll_frames(strip, speed=SCROLL_SPEED, fps=MOTION_FPS, scale=MOTION_SCALE)

            return self._play_moving({**key, "scroll": 1}, "scrolling text", scrolling, keep)
        if "image" in cmd:
            return self._play(self.render_images([cmd["image"]], 2.0, background), "image", keep)
        if "images" in cmd:
            images = cmd["images"]
            if not isinstance(images, (list, tuple)):
                raise ValueError("images must be a list of base64 images")
            return self._play(self.render_images(list(images), seconds, background), "images", keep)
        if "video" in cmd:
            return self._play(self.save_video(cmd["video"]), "video", keep)
        if "file" in cmd:
            path = str(cmd["file"])
            if not os.path.isfile(path):
                raise ValueError(f"no file {path} on the speech box")
            return self._play(path, "file", keep)
        if cmd.get("logo"):
            return self._play_moving({"logo": 1}, "logo", lambda: logo_frames(scale=MOTION_SCALE), keep)
        if cmd.get("reset"):
            return self._play(BOOT_VIDEO, "reset")
        raise ValueError("send one of text, image, images, video, file, logo or reset (or status)")

    def _status(self) -> Dict[str, Any]:
        out = self.mpv.status()
        with self._state_lock:
            out["rendering"] = self._rendering
            out["kept"] = self._kept
            out["keeping_paused"] = time.monotonic() < self._paused_until
        return out

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("status"):
            return await asyncio.to_thread(self._status)
        return await asyncio.to_thread(self._show, command)
