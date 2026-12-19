# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""Tests of the stop analysis used by the e-stop step of full_mapping_navigation.sh."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / 'sim'))
from motion import analyse_stop, displacement, speeds  # noqa: E402, I100

DT = 0.05   # /truth at 20 Hz


def drive_then_brake(v=0.3, t_trigger=3.0, t_stop=3.4, end=15.0):
    """Return samples of driving +x at v, braking linearly to 0 from t_trigger to t_stop."""
    samples, x = [], 0.0
    t = 0.0
    while t <= end + 1e-9:
        samples.append((t, x, 0.0, 0.0))
        if t < t_trigger:
            speed = v
        elif t < t_stop:
            speed = v * (t_stop - t) / (t_stop - t_trigger)
        else:
            speed = 0.0
        x += speed * DT
        t = round(t + DT, 6)
    return samples


def test_speeds_constant():
    rates = speeds([(i * DT, 0.2 * i * DT, 0.0, 0.0) for i in range(20)])
    assert rates and all(v == pytest.approx(0.2) for _, v, _ in rates)


def test_stop_time_and_distance():
    result = analyse_stop(drive_then_brake(), t_trigger=3.0)
    # 0.1 s speed window: below 0.02 m/s a little after the speed is ~0
    assert 0.3 < result.stop_time < 0.5
    assert result.distance == pytest.approx(0.3 * 0.4 / 2, abs=0.02)
    assert result.speed_at_trigger == pytest.approx(0.3, abs=0.01)
    assert result.max_speed_after < 0.02
    assert result.hold > 11.0


def test_never_stops():
    samples = [(i * DT, 0.3 * i * DT, 0.0, 0.0) for i in range(200)]
    result = analyse_stop(samples, t_trigger=3.0)
    assert result.stop_time is None
    assert result.distance == pytest.approx(0.3 * (samples[-1][0] - 3.0), abs=0.02)


def test_moving_again_after_stop_counts_from_the_last_stop():
    samples = drive_then_brake(end=6.0)
    t0, x0 = samples[-1][0], samples[-1][1]
    samples += [(t0 + i * DT, x0 + 0.1 * i * DT, 0.0, 0.0) for i in range(1, 20)]
    samples += [(samples[-1][0] + i * DT, samples[-1][1], 0.0, 0.0) for i in range(1, 40)]
    result = analyse_stop(samples, t_trigger=3.0)
    assert result.stop_time > 3.0


def test_displacement():
    samples = [(0.0, 1.0, 1.0, 0.0), (0.1, 1.003, 1.004, math.radians(2.0))]
    dist, turn = displacement(samples)
    assert dist == pytest.approx(0.005)
    assert turn == pytest.approx(math.radians(2.0))
    assert displacement([]) == (0.0, 0.0)
