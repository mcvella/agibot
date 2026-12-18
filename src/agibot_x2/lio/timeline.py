"""Sensor stamps on one unbroken time line, across steps of the clock that writes them.

The X2 stamps its lidar sweeps and IMU samples with the computer's clock. When that clock is
stepped, the stamps jump with it, and an estimator that integrates the IMU over the time between
stamps takes the jump for time that passed. On one X2 a time service stepped the clock forward
by 5 s every hour and something else set it back within the second: the estimator integrated
one IMU sample over 5 s, then got no sample it would take for the 5 s the stamps needed to pass
the ones it had seen, and its pose left the building.

A step shows in two ways at once: consecutive IMU stamps are not one sample apart, and the
stamps move against a clock that is never stepped (``time.monotonic()`` when the samples were
taken). Samples that are missing show only the first way. ``Timeline`` watches the IMU, which
is dense enough to place a step to within one sample, and keeps a shift that takes the steps
out again; the lidar's stamps get the same shift.
"""

import math
from typing import Any, List, Optional, Tuple


class Timeline:
    """Maps stamps to times that run on as if the clock had never been stepped.

    ``imu(stamp, mono, item)`` returns the ``(time, item)`` pairs to pass on now: usually the one
    given; none while a jump is being told from a stray sample; several once it has been.
    ``cloud(stamp)`` returns a sweep's time, or ``None`` for a sweep to leave out.
    """

    def __init__(self, min_step_s: float = 0.05, min_forward_step_s: float = 0.1, confirm: int = 3):
        # A jump smaller than this is not treated as a step: backward it is a repeated sample.
        self.min_step_s = min_step_s
        # Forward, a few samples lost on a busy computer look the same as a small step, and are
        # harmless taken as the gap they are: only a larger jump forward is looked at as a step.
        self.min_forward_step_s = min_forward_step_s
        # This many samples in a row on the far side of a jump settle that it happened.
        self.confirm = confirm
        self.shift = 0.0  # added to a stamp to put it on the time line
        self.steps = 0
        self.last_step_s = 0.0  # positive: the clock went forward
        self.gaps = 0  # jumps forward that were missing samples, with the clock unchanged
        self.dropped = 0  # IMU samples not passed on: repeats and strays
        self.clouds_off = 0  # sweeps left out: their stamps fit neither side of a step
        self._last: Optional[float] = None  # the last IMU sample passed on, on the time line
        self._dt = 0.0  # the usual time between IMU samples, once known
        self._ref = 0.0  # stamp minus monotonic time, while nothing steps
        self._pending: List[Tuple[float, Any]] = []
        self._prev_shift: Optional[float] = None
        self._step_at = -math.inf  # where on the time line the last step was
        self._lag: Optional[float] = None  # how far behind the newest IMU sample a sweep starts
        self._last_cloud = -math.inf

    @property
    def unsettled(self) -> bool:
        """True while samples are held back because the stamps jumped and it is not clear why."""
        return bool(self._pending)

    def status(self) -> dict:
        return {
            "steps": self.steps,
            "last_step_s": round(self.last_step_s, 4),
            "shift_s": round(self.shift, 4),
            "gaps": self.gaps,
            "sweeps_left_out": self.clouds_off,
        }

    def _on_line(self, spacing: float) -> bool:
        # Up to a few samples may be missing without it being a jump.
        return 0.0 < spacing <= max(self.min_step_s, 5.0 * self._dt if self._dt else 0.5)

    def _pass(self, stamp: float, mono: float) -> float:
        t = stamp + self.shift
        if self._last is not None:
            spacing = t - self._last
            self._dt = spacing if not self._dt else self._dt + 0.05 * (spacing - self._dt)
            self._ref += 0.02 * ((stamp - mono) - self._ref)
        else:
            self._ref = stamp - mono
        self._last = t
        return t

    def imu(self, stamp: float, mono: float, item: Any = None) -> List[Tuple[float, Any]]:
        if self._last is None:
            return [(self._pass(stamp, mono), item)]
        spacing = stamp + self.shift - self._last
        if -self.min_step_s < spacing <= 0.0:
            self.dropped += 1  # the same sample again
            return []
        if self._pending:
            if self._on_line(stamp - self._pending[-1][0]):
                self._pending.append((stamp, item))
                return self._settle(mono) if len(self._pending) >= self.confirm else []
            # Not a run after all: strays, whichever line this sample is on.
            self.dropped += len(self._pending)
            self._pending = []
        if self._on_line(spacing):
            return [(self._pass(stamp, mono), item)]
        self._pending = [(stamp, item)]
        return []

    def _settle(self, mono: float) -> List[Tuple[float, Any]]:
        assert self._last is not None
        # How far the stamps jumped: the first one past the jump was due one sample after the last.
        jump = self._pending[0][0] + self.shift - (self._last + self._dt)
        # How far they moved against the clock that is not stepped.
        moved = (self._pending[-1][0] - mono) - self._ref
        if jump < 0.0 or (jump >= self.min_forward_step_s and moved > 0.5 * jump):
            self._prev_shift = self.shift
            self._step_at = self._last
            self.shift -= jump
            self._ref += jump
            self.steps += 1
            self.last_step_s = jump
        else:
            self.gaps += 1  # the clock is as it was: the samples in between never came
        out = []
        for stamp, item in self._pending:
            self._last = stamp + self.shift
            out.append((self._last, item))
        self._pending = []
        return out

    def cloud(self, stamp: float) -> Optional[float]:
        t = stamp + self.shift
        if self._last is not None:
            if self._lag is None:
                self._lag = self._last - t
            want = self._last - self._lag
            if self._prev_shift is not None and self._last - self._step_at < 10.0:
                # A sweep from before the step, arriving after it, belongs to the shift before.
                t = min(t, stamp + self._prev_shift, key=lambda v: abs(v - want))
            if abs(t - want) > 1.0:
                if self.steps:
                    self.clouds_off += 1
                    return None
            else:
                self._lag += 0.1 * ((self._last - t) - self._lag)
        if t <= self._last_cloud:
            return None  # the same sweep again
        self._last_cloud = t
        return t
