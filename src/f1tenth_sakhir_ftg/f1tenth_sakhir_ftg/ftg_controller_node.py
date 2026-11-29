"""ROS 2 node wrapping FollowTheGapCore for ego and lead opponent vehicles."""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan

from f1tenth_sakhir_ftg.ftg_core import FTGConfig, FollowTheGapCore


class FTGControllerNode(Node):
    """Reactive Follow-the-Gap + Disparity Extender controller node."""

    def __init__(self):
        super().__init__('ftg_controller')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')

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
        self.declare_parameter('side_guard_dist', 0.45)
        self.declare_parameter('side_guard_gain', 0.85)
        self.declare_parameter('v_max', 8.6)
        self.declare_parameter('v_min', 2.6)
        self.declare_parameter('corner_slow_gain', 4.4)
        self.declare_parameter('brake_accel_eff', 4.8)
        self.declare_parameter('stop_margin', 0.98)
        self.declare_parameter('forward_cone_deg', 6.5)
        self.declare_parameter('wide_cone_deg', 11.5)
        self.declare_parameter('pass_speed_slope', 0.90)
        self.declare_parameter('pass_speed_base', 3.8)
        self.declare_parameter('lane_bias', 0.0)
        self.declare_parameter('follow_slow_dist', 0.0)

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
            side_guard_dist=float(self.get_parameter('side_guard_dist').value),
            side_guard_gain=float(self.get_parameter('side_guard_gain').value),
            v_max=float(self.get_parameter('v_max').value),
            v_min=float(self.get_parameter('v_min').value),
            corner_slow_gain=float(self.get_parameter('corner_slow_gain').value),
            brake_accel_eff=float(self.get_parameter('brake_accel_eff').value),
            stop_margin=float(self.get_parameter('stop_margin').value),
            forward_cone_deg=float(self.get_parameter('forward_cone_deg').value),
            wide_cone_deg=float(self.get_parameter('wide_cone_deg').value),
            pass_speed_slope=float(self.get_parameter('pass_speed_slope').value),
            pass_speed_base=float(self.get_parameter('pass_speed_base').value),
            lane_bias=float(self.get_parameter('lane_bias').value),
            follow_slow_dist=float(self.get_parameter('follow_slow_dist').value),
        )
        self.core = FollowTheGapCore(cfg)

        scan_topic = self.get_parameter('scan_topic').value
        drive_topic = self.get_parameter('drive_topic').value
        self.drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self._scan_cb, 10)
        self.get_logger().info(
            f'FTGControllerNode ready: {scan_topic} -> {drive_topic} (v_max={cfg.v_max:.1f} m/s)'
        )

    def _scan_cb(self, msg: LaserScan) -> None:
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
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
