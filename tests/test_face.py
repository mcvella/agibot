import asyncio
import base64
import io
import itertools
import json
import os
import shutil
import socket
import threading

import pytest
from PIL import Image

from agibot_g2 import face


class FakeMpv:
    """A unix socket that answers like mpv's JSON IPC."""

    def __init__(self, path):
        self.path = path
        self.commands = []
        self.watchers = []
        self.faces = []  # faces made on this player, stopped when the test ends
        self.props = {"path": "/dev/shm/boot_video.mp4", "time-pos": 1.5, "duration": 10.0, "loop-file": "inf"}
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(path)
        self.server.listen(5)
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            try:
                self._answer(conn)
            except (OSError, ValueError):
                conn.close()  # the client hung up first, as a face shutting down does

    def _answer(self, conn):
        req = json.loads(conn.makefile().readline())
        cmd = req["command"]
        self.commands.append(cmd)
        # an unrelated event first, like mpv sends
        conn.sendall(b'{"event":"playback-restart"}\n')
        data = None
        if cmd[0] == "observe_property":
            # stays open: mpv sends the current value, then every change
            conn.sendall((json.dumps({"request_id": req["request_id"], "error": "success"}) + "\n").encode())
            self.watchers.append(conn)
            self._notify(conn)
            return
        if cmd[0] == "loadfile":
            self.props["path"] = cmd[1]
        elif cmd[0] == "get_property":
            data = self.props.get(cmd[1])
        conn.sendall((json.dumps({"data": data, "request_id": req["request_id"], "error": "success"}) + "\n").encode())
        conn.close()
        if cmd[0] == "loadfile":
            for w in list(self.watchers):
                self._notify(w)

    def _notify(self, conn):
        try:
            conn.sendall((json.dumps({"event": "property-change", "id": 1, "name": "path", "data": self.props["path"]}) + "\n").encode())
        except OSError:
            self.watchers.remove(conn)

    def agibot_shows(self, path):
        """AgiBot's own software loading one of its videos into the player."""
        face.Mpv(self.path).command("loadfile", path, "replace")

    def close(self):
        for w in self.watchers:
            w.close()
        self.server.close()


_sockets = itertools.count()


@pytest.fixture
def mpv(tmp_path, monkeypatch):
    monkeypatch.setenv("VIAM_MODULE_DATA", str(tmp_path))
    # unix socket paths are short-limited, so not under tmp_path; numbered, since an id() can be reused by a later test
    path = f"/tmp/fake-mpv-{os.getpid()}-{next(_sockets)}.sock"
    fake = FakeMpv(path)
    yield fake
    for f in fake.faces:
        f._stop.set()  # a face left watching would find a later test's player and put its own face back there
    fake.close()
    os.remove(path)


def b64_image(size=(64, 32), color=(255, 0, 0), fmt="PNG"):
    buf = io.BytesIO()
    Image.new("RGB", size, color).save(buf, fmt)
    return base64.b64encode(buf.getvalue()).decode()


def make_face(mpv):
    f = face.G2Face("face", mpv=face.Mpv(mpv.path))
    mpv.faces.append(f)
    return f


needs_ffmpeg = pytest.mark.skipif(shutil.which("ffmpeg") is None, reason="needs ffmpeg")


def test_fit_image_letterboxes():
    out = face.fit_image(Image.new("RGB", (100, 100), (255, 0, 0)))
    assert out.size == (face.WIDTH, face.HEIGHT)
    assert out.getpixel((face.WIDTH // 2, face.HEIGHT // 2)) == (255, 0, 0)
    assert out.getpixel((10, face.HEIGHT // 2)) == (0, 0, 0)


def test_layout_text_short_fits_long_scrolls():
    assert face.layout_text("Hi") is not None
    assert face.layout_text("word " * 80) is None


def test_scroll_frames_loop():
    strip = face.text_strip("hello there", (255, 255, 255), (0, 0, 0), size=200)
    frames = list(face.scroll_frames(strip, speed=5000.0, fps=25))
    assert all(f.shape == (face.HEIGHT, face.WIDTH, 3) for f in frames)
    assert frames[0].max() == 0  # starts blank, with the text just off the right edge


def test_decode_rejects_garbage():
    with pytest.raises(ValueError):
        face.decode_image(base64.b64encode(b"not an image").decode())
    with pytest.raises(ValueError):
        face.parse_color("not-a-color", (0, 0, 0))
    assert face.parse_color("#00ff88", (0, 0, 0)) == (0, 255, 136)


async def test_status_and_reset(mpv):
    f = make_face(mpv)
    status = await f.do_command({"status": True})
    assert status["path"] == "/dev/shm/boot_video.mp4"
    assert status["duration"] == 10.0
    out = await f.do_command({"reset": True})
    assert out == {"playing": face.BOOT_VIDEO, "kind": "reset"}
    assert ["loadfile", face.BOOT_VIDEO, "replace"] in mpv.commands
    assert ["set_property", "loop-file", "inf"] in mpv.commands


async def test_unknown_command(mpv):
    with pytest.raises(ValueError):
        await make_face(mpv).do_command({"bogus": 1})


async def test_no_player():
    f = face.G2Face("face")
    f.mpv = face.Mpv("/tmp/does-not-exist.sock")
    with pytest.raises(RuntimeError, match="speech box"):
        await f.do_command({"reset": True})


async def test_video_is_saved_and_played(mpv, tmp_path):
    out = await make_face(mpv).do_command({"video": base64.b64encode(b"fake mp4").decode()})
    assert out["kind"] == "video"
    assert open(out["playing"], "rb").read() == b"fake mp4"
    assert mpv.props["path"] == out["playing"]


@needs_ffmpeg
async def test_text_image_and_images_render(mpv):
    f = make_face(mpv)
    out = await f.do_command({"text": "Hello", "color": "yellow"})
    assert out["kind"] == "text" and os.path.getsize(out["playing"]) > 0
    again = await f.do_command({"text": "Hello", "color": "yellow"})
    assert again["playing"] == out["playing"]  # cached
    out = await f.do_command({"image": "data:image/png;base64," + b64_image()})
    assert out["kind"] == "image"
    out = await f.do_command({"images": [b64_image(), b64_image(color=(0, 0, 255), fmt="JPEG")], "seconds_per_image": 0.4})
    assert out["kind"] == "images"
    assert mpv.props["path"] == out["playing"]
    with pytest.raises(ValueError):
        await f.do_command({"images": [b64_image(), "bm90IGFuIGltYWdl"]})


@needs_ffmpeg
async def test_long_text_scrolls_in_the_background(mpv, monkeypatch):
    monkeypatch.setattr(face, "SCROLL_SPEED", 40000.0)  # few frames, so the test is quick
    f = make_face(mpv)
    out = await f.do_command({"text": "word " * 80})
    assert out["rendering"] is True and out["kind"] == "scrolling text"
    for _ in range(200):
        if mpv.props["path"] == out["file"]:
            break
        await asyncio.sleep(0.05)
    assert mpv.props["path"] == out["file"]
    assert (await f.do_command({"status": True}))["rendering"] is None
    # made already, so it plays at once
    again = await f.do_command({"text": "word " * 80})
    assert again["playing"] == out["file"]


@needs_ffmpeg
async def test_a_newer_show_wins_over_a_slow_render(mpv, monkeypatch):
    monkeypatch.setattr(face, "SCROLL_SPEED", 40000.0)
    f = make_face(mpv)
    out = await f.do_command({"text": "other " * 80})
    await f.do_command({"reset": True})
    for _ in range(200):
        if os.path.exists(out["file"]):
            break
        await asyncio.sleep(0.05)
    await asyncio.sleep(0.2)
    assert mpv.props["path"] == face.BOOT_VIDEO


# ---------------------------------------------------------------- keeping the chosen face

AGIBOT_RES = "/home/agi/app/conf/agibot_voice/res"


async def wait_for(cond, seconds=3.0):
    for _ in range(int(seconds / 0.02)):
        if cond():
            return True
        await asyncio.sleep(0.02)
    return cond()


async def make_watching_face(mpv, monkeypatch):
    """A face whose watcher has already handled the player's starting file (AgiBot's boot video).

    Otherwise that first change can arrive after the test chooses a face and count as AgiBot putting its own back.
    """
    seen = []
    handle = face.G2Face._on_player_path

    def spy(self, now):
        handle(self, now)
        seen.append(now)

    monkeypatch.setattr(face.G2Face, "_on_player_path", spy)
    f = make_face(mpv)
    assert await wait_for(lambda: seen)
    return f


@pytest.fixture
def clip(tmp_path):
    def make(name):
        path = tmp_path / name
        path.write_bytes(b"fake mp4")
        return str(path)

    return make


async def test_face_comes_back_after_charging(mpv, clip, monkeypatch):
    """Plugging in: AgiBot plays its charging video, then its idle face; ours goes back up after that."""
    f = await make_watching_face(mpv, monkeypatch)
    ours = clip("bleep.mp4")
    await f.do_command({"file": ours})
    assert await wait_for(lambda: mpv.watchers)
    mpv.agibot_shows(f"{AGIBOT_RES}/charging.mp4")
    await asyncio.sleep(0.3)
    assert mpv.props["path"].endswith("charging.mp4")  # AgiBot's charging animation still shows
    mpv.agibot_shows(f"{AGIBOT_RES}/default.mp4")
    assert await wait_for(lambda: mpv.props["path"] == ours)
    assert (await f.do_command({"status": True}))["kept"] == ours
    await f.close()


async def test_reset_stops_keeping(mpv, clip, monkeypatch):
    f = await make_watching_face(mpv, monkeypatch)
    await f.do_command({"file": clip("zip.mp4")})
    await f.do_command({"reset": True})
    assert await wait_for(lambda: mpv.watchers)
    mpv.agibot_shows(f"{AGIBOT_RES}/default.mp4")
    await asyncio.sleep(0.3)
    assert mpv.props["path"].endswith("default.mp4")
    assert (await f.do_command({"status": True}))["kept"] is None
    await f.close()


async def test_keep_false_shows_once(mpv, clip, monkeypatch):
    f = await make_watching_face(mpv, monkeypatch)
    ours, once = clip("puff.mp4"), clip("hello.mp4")
    await f.do_command({"file": ours})
    await f.do_command({"file": once, "keep": False})
    assert mpv.props["path"] == once
    assert await wait_for(lambda: mpv.watchers)
    mpv.agibot_shows(f"{AGIBOT_RES}/default.mp4")
    assert await wait_for(lambda: mpv.props["path"] == ours)  # the kept face, not the one-off
    await f.close()


async def test_kept_face_survives_a_restart(mpv, clip):
    ours = clip("meh9.mp4")
    first = make_face(mpv)
    await first.do_command({"file": ours})
    await first.close()
    mpv.agibot_shows("/dev/shm/boot_video.mp4")  # the speech box restarted its player
    second = make_face(mpv)  # the module restarted: it reads what to keep and puts it back
    assert await wait_for(lambda: mpv.props["path"] == ours)
    await second.close()


async def test_a_deleted_face_is_not_kept(mpv, clip, monkeypatch):
    f = await make_watching_face(mpv, monkeypatch)
    ours = clip("gone.mp4")
    await f.do_command({"file": ours})
    os.remove(ours)
    assert await wait_for(lambda: mpv.watchers)
    mpv.agibot_shows(f"{AGIBOT_RES}/default.mp4")
    await asyncio.sleep(0.3)
    assert mpv.props["path"].endswith("default.mp4")
    assert (await f.do_command({"status": True}))["kept"] is None
    await f.close()


async def test_stops_fighting_agibot(mpv, clip, monkeypatch):
    monkeypatch.setattr(face, "MAX_RESTORES", 2)
    f = await make_watching_face(mpv, monkeypatch)
    ours = clip("snowman.mp4")
    await f.do_command({"file": ours})
    assert await wait_for(lambda: mpv.watchers)
    for _ in range(2):
        mpv.agibot_shows(f"{AGIBOT_RES}/default.mp4")
        assert await wait_for(lambda: mpv.props["path"] == ours)
    mpv.agibot_shows(f"{AGIBOT_RES}/default.mp4")  # the third time in a minute: leave AgiBot's face up
    await asyncio.sleep(0.3)
    assert mpv.props["path"].endswith("default.mp4")
    assert (await f.do_command({"status": True}))["keeping_paused"] is True
    await f.do_command({"file": ours})  # choosing a face again starts keeping again
    assert (await f.do_command({"status": True}))["keeping_paused"] is False
    await f.close()


async def test_watcher_reconnects_when_the_player_restarts(tmp_path, monkeypatch, clip):
    monkeypatch.setenv("VIAM_MODULE_DATA", str(tmp_path))
    monkeypatch.setattr(face, "WATCH_RETRY_S", 0.05)
    path = f"/tmp/fake-mpv-{os.getpid()}-restart.sock"
    first = FakeMpv(path)
    f = face.G2Face("face", mpv=face.Mpv(path))
    ours = clip("robot.mp4")
    await f.do_command({"file": ours})
    first.close()
    os.remove(path)
    second = FakeMpv(path)  # a new player, showing AgiBot's boot face
    try:
        assert await wait_for(lambda: second.props["path"] == ours)
    finally:
        await f.close()
        second.close()
        os.remove(path)
