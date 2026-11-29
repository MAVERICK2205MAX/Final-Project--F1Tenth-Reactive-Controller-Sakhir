import math
import numpy as np
from f1tenth_sakhir_ftg.ftg_core import FTGConfig, FollowTheGapCore


def test_straight_corridor_high_speed():
    ctrl = FollowTheGapCore(FTGConfig())
    n = 1080
    fov = 4.7
    angle_min = -fov / 2.0
    angle_inc = fov / n
    angles = angle_min + np.arange(n) * angle_inc

    # Simulate straight corridor with walls at +/- 1.13m
    ranges = np.full(n, 12.0, dtype=np.float64)
    for i, a in enumerate(angles):
        if abs(math.sin(a)) > 1e-3:
            wall_d = 1.13 / abs(math.sin(a))
            if wall_d < 12.0:
                ranges[i] = wall_d

    steer, speed, dbg = ctrl.compute_control(ranges, angle_min, angle_inc)
    assert abs(steer) < 0.08
    assert dbg['front_dist'] > 8.0
    assert speed > 0.3


def test_obstacle_dead_ahead_steers_into_gap():
    ctrl = FollowTheGapCore(FTGConfig())
    n = 1080
    fov = 4.7
    angle_min = -fov / 2.0
    angle_inc = fov / n
    angles = angle_min + np.arange(n) * angle_inc

    ranges = np.full(n, 12.0, dtype=np.float64)
    for i, a in enumerate(angles):
        if abs(math.sin(a)) > 1e-3:
            ranges[i] = min(12.0, 1.13 / abs(math.sin(a)))
        # Place obstacle slightly left-of-center around +5 deg at 2.5m
        if math.radians(-2.0) <= a <= math.radians(15.0):
            ranges[i] = min(ranges[i], 2.5)

    for _ in range(10):
        steer, speed, _ = ctrl.compute_control(ranges, angle_min, angle_inc)
    # Right side is wider open -> negative steering angle (right turn)
    assert steer < -0.05
    assert speed >= 2.6


def test_nan_and_inf_handling():
    ctrl = FollowTheGapCore(FTGConfig())
    ranges = np.full(1080, np.inf, dtype=np.float64)
    ranges[:50] = np.nan
    steer, speed, _ = ctrl.compute_control(ranges, -2.35, 4.7 / 1080)
    assert math.isfinite(steer)
    assert math.isfinite(speed)
