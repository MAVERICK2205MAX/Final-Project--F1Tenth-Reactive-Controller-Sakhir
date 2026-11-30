"""ROS 2 node wrapping FollowTheGapCore with adaptive speed control and 10-lap auto-stop."""

import csv
import json
import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String

from f1tenth_sakhir_ftg.ftg_core import FTGConfig, FollowTheGapCore


class FTGControllerNode(Node):
    """Reactive Follow-the-Gap + Disparity Extender controller with adaptive speed & auto-stop."""

    def __init__(self):
        super().__init__('ftg_controller')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('lap_count_topic', '/lap_count')
        self.declare_parameter('lap_summary_topic', '/ego/lap_summary')

        self.declare_parameter('fov_crop_deg', 95.0)
        self.declare_parameter('target_fov_deg', 76.0)
        self.declare_parameter('max_lidar_range', 12.0)
        self.declare_parameter('smooth_window', 3)
        self.declare_parameter('disparity_threshold', 0.28)
        self.declare_parameter('disparity_extend_radius', 0.35)
        self.declare_parameter('bubble_radius', 0.38)
        self.declare_parameter('fwd_bubble_radius', 0.48)
        self.declare_parameter('fwd_bubble_cone_deg', 11.5)
        self.declare_parameter('fwd_bubble_trigger_dist', 5.0)
        self.declare_parameter('min_gap_range', 1.15)
        self.declare_parameter('fallback_gap_range', 0.45)
        self.declare_parameter('plateau_ratio', 0.90)
        self.declare_parameter('gap_center_blend', 0.22)
        self.declare_parameter('steer_gain', 1.25)
        self.declare_parameter('max_steer', 0.4189)
        self.declare_parameter('steer_lpf_alpha', 0.72)
        self.declare_parameter('max_steer_rate', 0.0)
        self.declare_parameter('steer_speed_ref', 6.2)
        self.declare_parameter('steer_speed_pow', 1.0)
        self.declare_parameter('steer_lpf_speed_slope', 0.0)
        self.declare_parameter('side_guard_dist', 0.45)
        self.declare_parameter('side_guard_gain', 0.85)

        # Adaptive speed parameters (both legacy v_max/v_min and ftg_params.yaml keys supported)
        self.declare_parameter('v_max', 8.6)
        self.declare_parameter('v_min', 2.6)
        self.declare_parameter('max_speed', 8.6)
        self.declare_parameter('mid_speed', 5.4)
        self.declare_parameter('min_speed', 2.6)
        self.declare_parameter('obstacle_min_speed', 2.4)
        self.declare_parameter('straight_angle_thresh', 5.0)
        self.declare_parameter('medium_angle_thresh', 15.0)
        self.declare_parameter('clear_dist', 5.0)
        self.declare_parameter('slow_dist', 1.5)
        self.declare_parameter('obs_cone_deg', 20.0)
        self.declare_parameter('obs_corridor_half_width', 0.88)
        self.declare_parameter('accel_rate', 18.0)
        self.declare_parameter('decel_rate', 100.0)
        self.declare_parameter('control_dt', 0.02)

        self.declare_parameter('corner_slow_gain', 4.4)
        self.declare_parameter('brake_accel_eff', 4.8)
        self.declare_parameter('stop_margin', 0.98)
        self.declare_parameter('forward_cone_deg', 6.5)
        self.declare_parameter('wide_cone_deg', 11.5)
        self.declare_parameter('pass_speed_slope', 0.90)
        self.declare_parameter('pass_speed_base', 3.8)
        self.declare_parameter('corridor_brake_enable', False)
        self.declare_parameter('corridor_brake_hw', 0.88)
        self.declare_parameter('corridor_brake_turn_deg', 9.0)
        self.declare_parameter('lane_bias', 0.0)
        self.declare_parameter('follow_slow_dist', 0.0)

        # Auto-stop & reporting parameters
        self.declare_parameter('target_laps', 10)
        self.declare_parameter('enable_auto_stop', True)
        self.declare_parameter('wait_for_all_agents', False)
        self.declare_parameter('report_summary', True)
        self.declare_parameter('shutdown_on_finish', False)
        self.declare_parameter('all_done_topic', '/all_laps_done')
        self.declare_parameter('all_summary_topic', '/all_cars_summary')
        self.declare_parameter('csv_report_path', os.path.expanduser('~/f1tenth_final/sakhir_lap_report.csv'))

        v_max_val = float(self.get_parameter('v_max').value)
        v_min_val = float(self.get_parameter('v_min').value)
        max_speed_val = float(self.get_parameter('max_speed').value)
        min_speed_val = float(self.get_parameter('min_speed').value)

        cfg = FTGConfig(
            fov_crop_rad=math.radians(float(self.get_parameter('fov_crop_deg').value)),
            target_fov_rad=math.radians(float(self.get_parameter('target_fov_deg').value)),
            max_lidar_range=float(self.get_parameter('max_lidar_range').value),
            smooth_window=int(self.get_parameter('smooth_window').value),
            disparity_threshold=float(self.get_parameter('disparity_threshold').value),
            disparity_extend_radius=float(self.get_parameter('disparity_extend_radius').value),
            bubble_radius=float(self.get_parameter('bubble_radius').value),
            fwd_bubble_radius=float(self.get_parameter('fwd_bubble_radius').value),
            fwd_bubble_cone_deg=float(self.get_parameter('fwd_bubble_cone_deg').value),
            fwd_bubble_trigger_dist=float(self.get_parameter('fwd_bubble_trigger_dist').value),
            min_gap_range=float(self.get_parameter('min_gap_range').value),
            fallback_gap_range=float(self.get_parameter('fallback_gap_range').value),
            plateau_ratio=float(self.get_parameter('plateau_ratio').value),
            gap_center_blend=float(self.get_parameter('gap_center_blend').value),
            steer_gain=float(self.get_parameter('steer_gain').value),
            max_steer=float(self.get_parameter('max_steer').value),
            steer_lpf_alpha=float(self.get_parameter('steer_lpf_alpha').value),
            max_steer_rate=float(self.get_parameter('max_steer_rate').value),
            steer_speed_ref=float(self.get_parameter('steer_speed_ref').value),
            steer_speed_pow=float(self.get_parameter('steer_speed_pow').value),
            steer_lpf_speed_slope=float(self.get_parameter('steer_lpf_speed_slope').value),
            side_guard_dist=float(self.get_parameter('side_guard_dist').value),
            side_guard_gain=float(self.get_parameter('side_guard_gain').value),
            v_max=v_max_val,
            v_min=v_min_val,
            max_speed=max_speed_val,
            mid_speed=float(self.get_parameter('mid_speed').value),
            min_speed=min_speed_val,
            obstacle_min_speed=float(self.get_parameter('obstacle_min_speed').value),
            straight_angle_thresh=float(self.get_parameter('straight_angle_thresh').value),
            medium_angle_thresh=float(self.get_parameter('medium_angle_thresh').value),
            clear_dist=float(self.get_parameter('clear_dist').value),
            slow_dist=float(self.get_parameter('slow_dist').value),
            obs_cone_deg=float(self.get_parameter('obs_cone_deg').value),
            obs_corridor_half_width=float(self.get_parameter('obs_corridor_half_width').value),
            accel_rate=float(self.get_parameter('accel_rate').value),
            decel_rate=float(self.get_parameter('decel_rate').value),
            control_dt=float(self.get_parameter('control_dt').value),
            corner_slow_gain=float(self.get_parameter('corner_slow_gain').value),
            brake_accel_eff=float(self.get_parameter('brake_accel_eff').value),
            stop_margin=float(self.get_parameter('stop_margin').value),
            forward_cone_deg=float(self.get_parameter('forward_cone_deg').value),
            wide_cone_deg=float(self.get_parameter('wide_cone_deg').value),
            pass_speed_slope=float(self.get_parameter('pass_speed_slope').value),
            pass_speed_base=float(self.get_parameter('pass_speed_base').value),
            corridor_brake_enable=bool(self.get_parameter('corridor_brake_enable').value),
            corridor_brake_hw=float(self.get_parameter('corridor_brake_hw').value),
            corridor_brake_turn_deg=float(self.get_parameter('corridor_brake_turn_deg').value),
            lane_bias=float(self.get_parameter('lane_bias').value),
            follow_slow_dist=float(self.get_parameter('follow_slow_dist').value),
        )
        self.core = FollowTheGapCore(cfg)

        self.target_laps = int(self.get_parameter('target_laps').value)
        self.enable_auto_stop = bool(self.get_parameter('enable_auto_stop').value)
        self.wait_for_all_agents = bool(self.get_parameter('wait_for_all_agents').value)
        self.report_summary = bool(self.get_parameter('report_summary').value)
        self.shutdown_on_finish = bool(self.get_parameter('shutdown_on_finish').value)
        self.csv_report_path = os.path.expanduser(
            str(self.get_parameter('csv_report_path').value)
        )

        self.completed_laps = 0
        self.lap_times: list[float] = []
        self.fastest_lap: float | None = None
        self.total_elapsed: float = 0.0
        self.all_cars_data: dict | None = None
        self.odom_speed: float = 0.0
        self.has_odom: bool = False
        self.race_finished: bool = False
        self.finish_wall_time: float | None = None
        self.report_emitted: bool = False
        self.should_shutdown: bool = False

        scan_topic = self.get_parameter('scan_topic').value
        drive_topic = self.get_parameter('drive_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        lap_count_topic = self.get_parameter('lap_count_topic').value
        lap_summary_topic = self.get_parameter('lap_summary_topic').value
        all_done_topic = self.get_parameter('all_done_topic').value
        all_summary_topic = self.get_parameter('all_summary_topic').value

        self.drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self._scan_cb, 10)

        if self.enable_auto_stop:
            if self.wait_for_all_agents:
                self.create_subscription(Bool, all_done_topic, self._all_done_cb, 10)
                self.create_subscription(String, all_summary_topic, self._all_summary_cb, 10)
            else:
                self.create_subscription(Int32, lap_count_topic, self._lap_count_cb, 10)
                self.create_subscription(String, lap_summary_topic, self._lap_summary_cb, 10)
            self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
            self.stop_timer = self.create_timer(0.02, self._stop_timer_cb)

        self.get_logger().info(
            f'FTGControllerNode ready: {scan_topic} -> {drive_topic} '
            f'(max_speed={cfg.max_speed:.1f} m/s, auto_stop={self.enable_auto_stop}, '
            f'target_laps={self.target_laps}, shutdown_on_finish={self.shutdown_on_finish})'
        )

    def _publish_zero_drive(self, stamp=None) -> None:
        cmd = AckermannDriveStamped()
        cmd.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        cmd.drive.steering_angle = 0.0
        cmd.drive.speed = 0.0
        self.drive_pub.publish(cmd)

    def _trigger_finish(self) -> None:
        if not self.race_finished:
            self.race_finished = True
            self.finish_wall_time = time.monotonic()
            self._publish_zero_drive()
            self.get_logger().info(
                f'Target {self.target_laps} laps reached! Engaging auto-stop...'
            )

    def _lap_count_cb(self, msg: Int32) -> None:
        self.completed_laps = int(msg.data)
        if self.enable_auto_stop and self.completed_laps >= self.target_laps:
            self._trigger_finish()

    def _lap_summary_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        self.completed_laps = int(data.get('completed_laps', self.completed_laps))
        laps = data.get('lap_times', [])
        if laps:
            self.lap_times = [float(x) for x in laps]
        self.fastest_lap = data.get('fastest_lap', self.fastest_lap)
        self.total_elapsed = float(data.get('total_elapsed', self.total_elapsed))
        if self.enable_auto_stop and self.completed_laps >= self.target_laps:
            self._trigger_finish()

    def _all_done_cb(self, msg: Bool) -> None:
        if self.enable_auto_stop and bool(msg.data):
            self._trigger_finish()

    def _all_summary_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        self.all_cars_data = data
        if self.enable_auto_stop and bool(data.get('all_done', False)):
            self._trigger_finish()

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_speed = abs(float(msg.twist.twist.linear.x))
        self.has_odom = True

    def _emit_final_report(self) -> None:
        self.report_emitted = True
        if not self.report_summary:
            return

        if self.wait_for_all_agents and self.all_cars_data:
            cars = self.all_cars_data.get('cars', [])
            tot_col = int(self.all_cars_data.get('total_collisions', 0))
            ego_ot = int(self.all_cars_data.get('ego_overtakes', 0))
            border = '=' * 72
            lines = [
                '',
                border,
                '  CHALLENGE 2 COMPLETE — ISLAM KAZI MD MAJHARUL (20251588)',
                border,
            ]
            for c in cars:
                l10 = c.get('lap_times', [])[: self.target_laps]
                best = c.get('fastest_lap')
                b_str = f'{best:.3f} s' if best is not None else 'N/A'
                lines.append(
                    f"  {c['name']:4s}: {c['completed_laps']}/{self.target_laps} laps | "
                    f"Fastest: {b_str} | Total(10): {sum(l10):.2f}s | "
                    f"Col: {c['collisions']} | OT: {c['overtakes']}"
                )
            lines.append('-' * 72)
            lines.append(f'  EGO Overtakes: {ego_ot}   |   Total Collisions (All 4): {tot_col}')
            lines.append(
                f'  CHALLENGE 2 COMPLETE: ALL 4 ROBOTS 10/10 LAPS | {tot_col} COLLISIONS'
            )
            lines.append(border)
            print('\n'.join(lines), flush=True)

            if self.csv_report_path:
                out_dir = os.path.dirname(os.path.abspath(self.csv_report_path))
                os.makedirs(out_dir, exist_ok=True)
                with open(self.csv_report_path, 'w', newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow(['robot', 'lap', 'lap_time_s', 'fastest_lap_s', 'collisions', 'overtakes'])
                    for c in cars:
                        b = c.get('fastest_lap', '')
                        for idx, lt in enumerate(c.get('lap_times', [])[: self.target_laps], start=1):
                            writer.writerow([c['name'], idx, f'{lt:.4f}', b, c['collisions'], c['overtakes']])
                self.get_logger().info(f'Saved 4-robot Challenge 2 report to: {self.csv_report_path}')
            return

        laps = self.lap_times[: self.target_laps] if self.lap_times else []
        fastest = min(laps) if laps else self.fastest_lap
        total = sum(laps) if laps else self.total_elapsed

        border = '=' * 64
        lines = [
            '',
            border,
            '  F1TENTH SAKHIR FINAL REPORT — ISLAM KAZI MD MAJHARUL (20251588)',
            border,
        ]
        for idx, lt in enumerate(laps, start=1):
            mark = '  <-- FASTEST' if fastest is not None and abs(lt - fastest) < 1e-4 else ''
            lines.append(f'  Lap {idx:2d}: {lt:7.3f} s{mark}')
        lines.append('-' * 64)
        fastest_str = f'{fastest:.3f} s' if fastest is not None else 'N/A'
        lines.append(f'  Fastest Lap Time   : {fastest_str}')
        lines.append(f'  Total Elapsed Time : {total:.3f} s')
        lines.append('  STATUS: 10 LAPS COMPLETED - AUTO STOPPED')
        lines.append(border)
        print('\n'.join(lines), flush=True)

        if self.csv_report_path:
            out_dir = os.path.dirname(os.path.abspath(self.csv_report_path))
            os.makedirs(out_dir, exist_ok=True)
            with open(self.csv_report_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['lap', 'lap_time_s', 'is_fastest'])
                for idx, lt in enumerate(laps, start=1):
                    is_best = fastest is not None and abs(lt - fastest) < 1e-4
                    writer.writerow([idx, f'{lt:.4f}', str(is_best)])
                writer.writerow(['FASTEST', f'{fastest:.4f}' if fastest is not None else '', ''])
                writer.writerow(['TOTAL_ELAPSED', f'{total:.4f}', '10 LAPS COMPLETED - AUTO STOPPED'])
            self.get_logger().info(f'Saved final lap timing report to: {self.csv_report_path}')

    def _stop_timer_cb(self) -> None:
        if not self.race_finished:
            return
        self._publish_zero_drive()

        elapsed_stop = time.monotonic() - (self.finish_wall_time or time.monotonic())
        stopped_by_odom = self.has_odom and self.odom_speed < 0.05
        # Wait at least 2.0s while commanding 0.0 (or until velocity < 0.05 m/s after 2.0s, max 3.5s)
        if not self.report_emitted and (
            (elapsed_stop >= 2.0 and (not self.has_odom or stopped_by_odom))
            or elapsed_stop >= 3.5
        ):
            self._emit_final_report()
            if self.shutdown_on_finish:
                self.get_logger().info('shutdown_on_finish=true — shutting down controller node cleanly.')
                self.should_shutdown = True

    def _scan_cb(self, msg: LaserScan) -> None:
        if self.race_finished:
            self._publish_zero_drive(msg.header.stamp)
            return
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        steer, speed, _ = self.core.compute_control(
            ranges, float(msg.angle_min), float(msg.angle_increment)
        )
        cmd = AckermannDriveStamped()
        cmd.header.stamp = msg.header.stamp
        cmd.drive.steering_angle = float(steer)
        cmd.drive.speed = float(speed)
        self.drive_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FTGControllerNode()
    try:
        while rclpy.ok() and not node.should_shutdown:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
