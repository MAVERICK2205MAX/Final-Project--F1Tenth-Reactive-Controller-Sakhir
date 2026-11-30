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


def test_adaptive_speed_straight_vs_obstacle_and_corner():
    cfg = FTGConfig(max_speed=8.6, mid_speed=5.4, min_speed=2.6, obstacle_min_speed=2.4, brake_accel_eff=8.5)
    ctrl = FollowTheGapCore(cfg)
    n = 1080
    fov = 4.7
    angle_min = -fov / 2.0
    angle_inc = fov / n
    angles = angle_min + np.arange(n) * angle_inc

    # Clear straight -> ramps up to max_speed
    straight = np.full(n, 12.0, dtype=np.float64)
    for i, a in enumerate(angles):
        if abs(math.sin(a)) > 1e-3:
            straight[i] = min(12.0, 1.13 / abs(math.sin(a)))
    for _ in range(30):
        _, spd_straight, dbg_s = ctrl.compute_control(straight, angle_min, angle_inc)
    assert spd_straight >= 8.4
    assert dbg_s['v_steer'] == 8.6
    assert dbg_s['v_obs'] == 8.6

    # Obstacle 1.4m ahead inside +-20 deg -> ramps down quickly to obstacle_min_speed
    blocked = straight.copy()
    blocked[np.abs(angles) <= math.radians(8.0)] = 1.4
    for _ in range(4):
        _, spd_obs, dbg_o = ctrl.compute_control(blocked, angle_min, angle_inc)
    assert dbg_o['v_obs'] == 2.4
    assert spd_obs <= 2.6


def test_controller_node_auto_stop_and_csv(tmp_path):
    import json
    import time
    import rclpy
    from rclpy.parameter import Parameter
    from std_msgs.msg import Int32, String
    from nav_msgs.msg import Odometry
    from f1tenth_sakhir_ftg.ftg_controller_node import FTGControllerNode

    csv_file = tmp_path / 'report.csv'
    rclpy.init()
    try:
        node = FTGControllerNode(
            parameter_overrides=[
                Parameter('target_laps', value=10),
                Parameter('enable_auto_stop', value=True),
                Parameter('shutdown_on_finish', value=False),
                Parameter('csv_report_path', value=str(csv_file)),
            ]
        )
        # Cannot pass parameter_overrides to __init__ unless **kwargs forwarded; set attributes directly if needed
    except TypeError:
        rclpy.shutdown()
        rclpy.init()
        node = FTGControllerNode()
        node.target_laps = 10
        node.enable_auto_stop = True
        node.shutdown_on_finish = False
        node.csv_report_path = str(csv_file)

    try:
        sum_msg = String()
        sum_msg.data = json.dumps({
            'completed_laps': 10,
            'lap_times': [86.5] * 10,
            'fastest_lap': 86.5,
            'total_elapsed': 865.0,
        })
        node._lap_summary_cb(sum_msg)
        assert node.race_finished is True

        odom = Odometry()
        odom.twist.twist.linear.x = 0.0
        node._odom_cb(odom)
        # Simulate > 2.0s after finish
        node.finish_wall_time = time.monotonic() - 2.1
        node._stop_timer_cb()
        assert node.report_emitted is True
        assert csv_file.exists()
        assert '10 LAPS COMPLETED - AUTO STOPPED' in csv_file.read_text()
        node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
