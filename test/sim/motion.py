# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""Speed and stop analysis of ground truth samples (no ROS, unit tested)."""
from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

# (t [s], x [m], y [m], yaw [rad]), t on one clock (the /truth stamps)
Sample = Tuple[float, float, float, float]


def speeds(samples: Sequence[Sample], window: float = 0.1) -> List[Tuple[float, float, float]]:
    """
    Return (t, linear speed, |yaw rate|) per sample, over the past window seconds.

    The first samples, without one at least window seconds before, are left out.
    """
    out = []
    j = 0
    for t, x, y, yaw in samples:
        while j + 1 < len(samples) and t - samples[j + 1][0] >= window:
            j += 1
        t0, x0, y0, yaw0 = samples[j]
        dt = t - t0
        if dt < window * 0.5:
            continue
        dyaw = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
        out.append((t, math.hypot(x - x0, y - y0) / dt, abs(dyaw) / dt))
    return out


@dataclass
class StopResult:
    """How the robot stopped after a trigger at t_trigger."""

    stop_time: Optional[float]   # s from the trigger until it stayed below the limit
    distance: float              # path length from the trigger to the stop [m]
    speed_at_trigger: float      # m/s
    max_speed_after: float       # max linear speed from the stop to the end [m/s]
    max_yaw_rate_after: float    # max |yaw rate| from the stop to the end [rad/s]
    hold: float                  # s of data after the stop


def analyse_stop(samples: Sequence[Sample], t_trigger: float,
                 limit: float = 0.02, window: float = 0.1) -> StopResult:
    """
    Analyse how the robot stopped after t_trigger.

    The stop time is when the linear speed went below limit and stayed there
    until the last sample (None if it is above limit at the end).
    """
    rates = speeds(samples, window)
    before = [s for s in rates if s[0] <= t_trigger]
    after = [s for s in rates if s[0] > t_trigger]
    speed_at_trigger = before[-1][1] if before else 0.0
    t_stop = t_trigger
    for t, v, _ in after:
        if v >= limit:
            t_stop = None
        elif t_stop is None:
            t_stop = t
    if t_stop is None:
        end = samples[-1][0] if samples else t_trigger
        return StopResult(None, _path(samples, t_trigger, end), speed_at_trigger,
                          max(v for _, v, _ in after), 0.0, 0.0)
    rest = [s for s in after if s[0] >= t_stop]
    return StopResult(
        stop_time=t_stop - t_trigger,
        distance=_path(samples, t_trigger, t_stop),
        speed_at_trigger=speed_at_trigger,
        max_speed_after=max((v for _, v, _ in rest), default=0.0),
        max_yaw_rate_after=max((w for _, _, w in rest), default=0.0),
        hold=(samples[-1][0] - t_stop) if samples else 0.0,
    )


def displacement(samples: Sequence[Sample]) -> Tuple[float, float]:
    """Return (largest distance from the first sample [m], largest yaw change [rad])."""
    if not samples:
        return 0.0, 0.0
    _, x0, y0, yaw0 = samples[0]
    dist = max(math.hypot(x - x0, y - y0) for _, x, y, _ in samples)
    turn = max(abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
               for _, _, _, yaw in samples)
    return dist, turn


def _path(samples: Sequence[Sample], t0: float, t1: float) -> float:
    """Return the path length between t0 and t1 (from the last sample at or before t0)."""
    points = [(x, y) for t, x, y, _ in samples if t0 < t <= t1]
    earlier = [(x, y) for t, x, y, _ in samples if t <= t0]
    if earlier:
        points.insert(0, earlier[-1])
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
