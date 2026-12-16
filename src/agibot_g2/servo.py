"""Joint servo streaming shared by every G2 joint group.

``Robot.joint_control_request`` plans a move and blocks until the joints arrive, so a trajectory sent
through it as a series of targets stops at each one. ``Robot.joint_servo_control`` takes a fresh
position every control period and moves straight on; the GDK docs ask for it at 100 Hz. The arms,
head and body share one GDK object, so one loop here samples every trajectory being followed and
sends all of their joints in a single request per period.
"""

import threading
import time
from typing import List, Optional, Sequence, Tuple

from . import gdk

PERIOD_S = 0.01
# The GDK docs ask for a control period a little longer than the period requests are sent at.
CONTROL_PERIOD_S = 0.012

Points = List[Tuple[float, List[float]]]


def interpolate(points: Sequence[Tuple[float, Sequence[float]]], t: float) -> List[float]:
    """Joint positions at time t along timed points (held at the ends)."""
    if t <= points[0][0]:
        return list(points[0][1])
    if t >= points[-1][0]:
        return list(points[-1][1])
    lo, hi = 0, len(points) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if points[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    (t0, a), (t1, b) = points[lo], points[hi]
    f = (t - t0) / (t1 - t0)
    return [x + f * (y - x) for x, y in zip(a, b)]


def supported() -> bool:
    """Whether the installed GDK has joint servo control."""
    return gdk.has("Robot") and gdk.has("JointServoControlReq") and hasattr(gdk.sdk().Robot, "joint_servo_control")


def send(joint_names: Sequence[str], positions: Sequence[float]) -> None:
    """Send one servo request, blocking this thread until the GDK takes it."""
    req = gdk.sdk().JointServoControlReq()
    req.control_period = CONTROL_PERIOD_S
    req.joint_names = list(joint_names)
    req.joint_positions = [float(p) for p in positions]
    result = gdk.call_blocking("Robot", "joint_servo_control", req)
    if isinstance(result, int) and result != 0:
        raise RuntimeError(f"joint_servo_control failed ({result})")


class Track:
    """A timed trajectory for some joints, followed from the moment it is added to the loop.

    ``points`` may still grow while the track is followed; past its last point the joints hold there.
    ``error`` is set if a servo request carrying this track failed, and the track is then dropped.
    """

    def __init__(self, joint_names: Sequence[str], points: Points):
        self.joint_names = list(joint_names)
        self.points = points
        self.start = 0.0
        self.error: Optional[BaseException] = None

    def elapsed(self) -> float:
        return time.monotonic() - self.start


class _Loop:
    def __init__(self) -> None:
        self._tracks: List[Track] = []
        self._cond = threading.Condition()
        self._thread: Optional[threading.Thread] = None

    def add(self, track: Track) -> None:
        with self._cond:
            track.start = time.monotonic()
            self._tracks.append(track)
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="g2-servo", daemon=True)
                self._thread.start()
            self._cond.notify()

    def remove(self, track: Track) -> None:
        with self._cond:
            if track in self._tracks:
                self._tracks.remove(track)

    def _run(self) -> None:
        next_tick = time.monotonic()
        while True:
            with self._cond:
                while not self._tracks:
                    self._cond.wait()
                    next_tick = time.monotonic()
                tracks = list(self._tracks)
            now = time.monotonic()
            names: List[str] = []
            positions: List[float] = []
            for track in tracks:
                names += track.joint_names
                positions += interpolate(track.points, now - track.start + PERIOD_S)
            try:
                send(names, positions)
            except Exception as e:  # noqa: BLE001 - handed to every track in the request
                with self._cond:
                    for track in tracks:
                        track.error = e
                        if track in self._tracks:
                            self._tracks.remove(track)
            next_tick += PERIOD_S
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()


LOOP = _Loop()
