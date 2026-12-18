"""Sensor stamps across steps of the clock that writes them (``agibot_x2.lio.timeline``)."""

import numpy as np
import pytest

from agibot_x2.lio.timeline import Timeline

DT = 0.005  # a 200 Hz IMU


def _feed(tl, real_times, clock, late=0.002):
    """Samples measured at ``real_times``, stamped by a clock that is ``clock(t)`` ahead, arriving ``late`` after."""
    out = []
    for i, t in enumerate(real_times):
        out += tl.imu(t + clock(t), t + late, i)
    return out


def _times(n, start=100.0):
    return start + DT * np.arange(n)


def test_a_steady_stream_passes_as_it_is_and_a_repeat_is_left_out():
    tl = Timeline()
    real = _times(200)
    out = _feed(tl, real, lambda t: 0.0)
    assert [i for _, i in out] == list(range(200))
    np.testing.assert_allclose([t for t, _ in out], real)
    assert tl.imu(real[-1], real[-1] + 0.01, "again") == []
    assert tl.imu(real[-2], real[-1] + 0.01, "older") == []
    assert tl.steps == 0 and tl.dropped == 2 and not tl.unsettled


def test_a_step_forward_and_the_step_back_leave_one_unbroken_time_line():
    # What one X2 got every hour: its clock put 5 s forward, and back within the second.
    tl = Timeline()
    real = _times(1000)
    out = _feed(tl, real, lambda t: 5.04 if 101.0 <= t < 102.0 else 0.0)
    # Every sample is passed on, in order, one sample after the other.
    assert [i for _, i in out] == list(range(1000))
    np.testing.assert_allclose(np.diff([t for t, _ in out]), DT, atol=1e-6)
    assert tl.steps == 2
    assert tl.last_step_s == pytest.approx(-5.04, abs=1e-6)
    assert tl.shift == pytest.approx(0.0, abs=1e-6)


def test_samples_past_a_jump_wait_until_it_is_clear_what_it_was():
    tl = Timeline(confirm=3)
    real = _times(100)
    _feed(tl, real, lambda t: 0.0)
    t = real[-1]
    assert tl.imu(t + DT - 2.0, t + DT, "a") == [] and tl.unsettled
    assert tl.imu(t + 2 * DT - 2.0, t + 2 * DT, "b") == []
    out = tl.imu(t + 3 * DT - 2.0, t + 3 * DT, "c")
    assert [i for _, i in out] == ["a", "b", "c"] and not tl.unsettled
    np.testing.assert_allclose([s for s, _ in out], [t + DT, t + 2 * DT, t + 3 * DT], atol=1e-6)
    assert tl.steps == 1 and tl.shift == pytest.approx(2.0)


def test_missing_samples_are_a_gap_and_not_a_step():
    # Half a second of samples never came: the stamps moved on with the steady clock.
    tl = Timeline()
    real = np.concatenate([_times(200), _times(200, start=101.5)])
    out = _feed(tl, real, lambda t: 0.0)
    np.testing.assert_allclose([t for t, _ in out], real)
    assert tl.steps == 0 and tl.gaps == 1 and tl.shift == 0.0


def test_a_few_samples_lost_are_a_gap_even_when_the_rest_arrive_early():
    # 60 ms of samples lost, and the ones after it handed over sooner than usual: against the
    # steady clock that looks like a small step forward. It is too small to be taken for one.
    tl = Timeline()
    real = np.concatenate([_times(200), _times(200, start=101.06)])
    out = []
    for i, t in enumerate(real):
        out += tl.imu(t, t + (0.040 if t < 101.0 else 0.001), i)
    np.testing.assert_allclose([t for t, _ in out], real)
    assert tl.steps == 0 and tl.gaps == 1


def test_samples_handed_over_late_in_a_burst_are_not_a_step():
    # The reader stalled for 0.4 s and then took everything at once.
    tl = Timeline()
    real = _times(400)
    out = []
    for i, t in enumerate(real):
        out += tl.imu(t, max(t, 100.9) if 100.5 <= t < 100.9 else t, i)
    np.testing.assert_allclose([t for t, _ in out], real)
    assert tl.steps == 0 and tl.gaps == 0


def test_one_stray_sample_is_left_out():
    tl = Timeline()
    real = _times(100)
    _feed(tl, real, lambda t: 0.0)
    t = real[-1]
    assert tl.imu(t - 3.0, t + DT, "stray") == []
    out = tl.imu(t + DT, t + DT, "next")
    assert [i for _, i in out] == ["next"] and out[0][0] == pytest.approx(t + DT)
    assert tl.steps == 0 and tl.dropped == 1 and not tl.unsettled


def test_sweeps_get_the_shift_of_the_side_of_the_step_they_were_stamped_on():
    tl = Timeline()
    real = _times(400)
    _feed(tl, real[:200], lambda t: 0.0)
    assert tl.cloud(real[199] - 0.15) == pytest.approx(real[199] - 0.15)  # a sweep starts 0.15 s behind the IMU
    # The clock goes back 3 s. The IMU has settled that when two sweeps arrive: one stamped
    # before the step, one after it.
    _feed(tl, real[200:260], lambda t: -3.0)
    assert tl.steps == 1 and tl.shift == pytest.approx(3.0, abs=1e-6)
    before, after = real[198], real[230]
    assert tl.cloud(before) == pytest.approx(before, abs=1e-6)
    assert tl.cloud(after - 3.0) == pytest.approx(after, abs=1e-6)
    # The same sweep again, and one whose stamp fits neither side, are left out.
    assert tl.cloud(after - 3.0) is None
    assert tl.cloud(real[259] + 40.0) is None and tl.clouds_off == 1
