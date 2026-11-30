"""Multi-agent ROS 2 bridge for f1tenth_gym supporting 1 to N vehicles (e.g. 4 robots in Challenge 2)."""

import numpy as np
import gym
import rclpy
from rclpy.node import Node
from transforms3d import euler

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, Int32MultiArray
from tf2_ros import TransformBroadcaster


class MultiAgentGymBridge(Node):
    """Bridges f110_gym:f110-v0 with N ROS 2 racecar namespaces and collision telemetry."""

    def __init__(self):
        super().__init__('multi_agent_gym_bridge')

        self.declare_parameter('map_path', '')
        self.declare_parameter('map_img_ext', '.png')
        self.declare_parameter('num_agent', 1)
        self.declare_parameter('scan_fov', 4.7)
        self.declare_parameter('scan_beams', 1080)
        self.declare_parameter('scan_distance_to_base_link', 0.0)
        self.declare_parameter('agent_namespaces', ['ego_racecar'])
        self.declare_parameter('initial_poses', [-0.026, 0.0, 1.5263])
        self.declare_parameter('sim_steps_per_tick', 1)
        self.declare_parameter('sim_speed_multiplier', 1.0)

        map_path = self.get_parameter('map_path').value
        map_ext = self.get_parameter('map_img_ext').value
        self.num_agents = int(self.get_parameter('num_agent').value)
        scan_fov = float(self.get_parameter('scan_fov').value)
        scan_beams = int(self.get_parameter('scan_beams').value)
        self.scan_dist = float(self.get_parameter('scan_distance_to_base_link').value)
        self.namespaces = list(self.get_parameter('agent_namespaces').value)
        poses_flat = list(self.get_parameter('initial_poses').value)
        self.sim_steps_per_tick = max(1, int(self.get_parameter('sim_steps_per_tick').value))
        self.sim_speed_multiplier = max(0.1, float(self.get_parameter('sim_speed_multiplier').value))

        if self.num_agents < 1:
            raise ValueError('num_agent must be >= 1')
        if len(self.namespaces) != self.num_agents:
            raise ValueError(f'Expected {self.num_agents} namespaces, got {len(self.namespaces)}')
        if len(poses_flat) != 3 * self.num_agents:
            raise ValueError(f'Expected {3 * self.num_agents} pose values, got {len(poses_flat)}')

        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / scan_beams

        init_poses = np.array(poses_flat, dtype=np.float64).reshape((self.num_agents, 3))
        self.env = gym.make(
            'f110_gym:f110-v0',
            map=map_path,
            map_ext=map_ext,
            num_agents=self.num_agents,
        )
        self.obs, _, self.done, _ = self.env.reset(init_poses)

        self.requested_speeds = np.zeros(self.num_agents, dtype=np.float64)
        self.requested_steers = np.zeros(self.num_agents, dtype=np.float64)
        self.drive_ready = [False] * self.num_agents
        self.sim_time = 0.0
        self.br = TransformBroadcaster(self)

        # Publishers & subscribers per agent
        self.scan_pubs = []
        self.odom_pubs = []
        self.ego_scan_alias_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.ego_odom_alias_pub = self.create_publisher(Odometry, '/odom', 10)
        self.collision_pub = self.create_publisher(Int32MultiArray, '/sim/collisions', 10)
        self.sim_time_pub = self.create_publisher(Float64, '/sim/time', 10)

        for idx, ns in enumerate(self.namespaces):
            scan_topic = f'/{ns}/scan'
            odom_topic = f'/{ns}/odom'
            drive_topic = '/drive' if idx == 0 else f'/{ns}/drive'
            self.scan_pubs.append(self.create_publisher(LaserScan, scan_topic, 10))
            self.odom_pubs.append(self.create_publisher(Odometry, odom_topic, 10))
            self.create_subscription(
                AckermannDriveStamped,
                drive_topic,
                lambda msg, agent_idx=idx: self._drive_cb(agent_idx, msg),
                10,
            )

        self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self._ego_reset_cb,
            10,
        )

        # Physics step scaled by sim_speed_multiplier; sensor/TF published every 2nd step (exact 50 Hz sim-time)
        self._tick_count = 0
        self.drive_timer = self.create_timer(0.01 / self.sim_speed_multiplier, self._step_timer_cb)

        self.get_logger().info(
            f'MultiAgentGymBridge started with {self.num_agents} agent(s): {self.namespaces} '
            f'(speed_multiplier={self.sim_speed_multiplier:.2f}x)'
        )
        if self.num_agents > 1:
            dists = []
            for idx in range(self.num_agents - 1):
                d = float(np.hypot(
                    init_poses[idx + 1, 0] - init_poses[idx, 0],
                    init_poses[idx + 1, 1] - init_poses[idx, 1],
                ))
                dists.append(f'{self.namespaces[idx]}->{self.namespaces[idx + 1]}={d:.2f} m')
            self.get_logger().info('Initial grid spacing: ' + ' | '.join(dists))

    def _drive_cb(self, idx: int, msg: AckermannDriveStamped) -> None:
        self.requested_speeds[idx] = float(msg.drive.speed)
        self.requested_steers[idx] = float(msg.drive.steering_angle)
        self.drive_ready[idx] = True

    def _ego_reset_cb(self, msg: PoseWithCovarianceStamped) -> None:
        rx = msg.pose.pose.position.x
        ry = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, rtheta = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        poses = np.column_stack([
            self.obs['poses_x'],
            self.obs['poses_y'],
            self.obs['poses_theta'],
        ])
        poses[0] = [rx, ry, rtheta]
        self.obs, _, self.done, _ = self.env.reset(poses)
        self.sim_time = 0.0

    def _step_timer_cb(self) -> None:
        self._tick_count += 1
        if all(self.drive_ready):
            actions = np.column_stack([self.requested_steers, self.requested_speeds])
            for _ in range(self.sim_steps_per_tick):
                self.obs, _, self.done, _ = self.env.step(actions)
                self.sim_time += 0.01
        if self._tick_count % 2 == 0:
            self._pub_timer_cb()

    def _pub_timer_cb(self) -> None:
        ts = self.get_clock().now().to_msg()

        # Collision & sim-time telemetry
        col_msg = Int32MultiArray()
        col_msg.data = [int(c > 0) for c in self.obs['collisions']]
        self.collision_pub.publish(col_msg)

        time_msg = Float64()
        time_msg.data = self.sim_time
        self.sim_time_pub.publish(time_msg)

        for idx, ns in enumerate(self.namespaces):
            # LaserScan
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = f'{ns}/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.0
            scan.range_max = 30.0
            scan.ranges = [float(r) for r in self.obs['scans'][idx]]
            self.scan_pubs[idx].publish(scan)
            if idx == 0:
                self.ego_scan_alias_pub.publish(scan)

            # Odometry
            px = float(self.obs['poses_x'][idx])
            py = float(self.obs['poses_y'][idx])
            pth = float(self.obs['poses_theta'][idx])
            vx = float(self.obs['linear_vels_x'][idx])
            vy = float(self.obs['linear_vels_y'][idx])
            wz = float(self.obs['ang_vels_z'][idx])
            quat = euler.euler2quat(0.0, 0.0, pth, axes='sxyz')

            odom = Odometry()
            odom.header.stamp = ts
            odom.header.frame_id = 'map'
            odom.child_frame_id = f'{ns}/base_link'
            odom.pose.pose.position.x = px
            odom.pose.pose.position.y = py
            odom.pose.pose.orientation.w = quat[0]
            odom.pose.pose.orientation.x = quat[1]
            odom.pose.pose.orientation.y = quat[2]
            odom.pose.pose.orientation.z = quat[3]
            odom.twist.twist.linear.x = vx
            odom.twist.twist.linear.y = vy
            odom.twist.twist.angular.z = wz
            self.odom_pubs[idx].publish(odom)
            if idx == 0:
                self.ego_odom_alias_pub.publish(odom)

            # TFs: map -> base_link, base_link -> laser, front wheels
            t_base = TransformStamped()
            t_base.header.stamp = ts
            t_base.header.frame_id = 'map'
            t_base.child_frame_id = f'{ns}/base_link'
            t_base.transform.translation.x = px
            t_base.transform.translation.y = py
            t_base.transform.rotation.w = quat[0]
            t_base.transform.rotation.x = quat[1]
            t_base.transform.rotation.y = quat[2]
            t_base.transform.rotation.z = quat[3]
            self.br.sendTransform(t_base)

            t_laser = TransformStamped()
            t_laser.header.stamp = ts
            t_laser.header.frame_id = f'{ns}/base_link'
            t_laser.child_frame_id = f'{ns}/laser'
            t_laser.transform.translation.x = self.scan_dist
            t_laser.transform.rotation.w = 1.0
            self.br.sendTransform(t_laser)

            w_quat = euler.euler2quat(0.0, 0.0, float(self.requested_steers[idx]), axes='sxyz')
            for side in ('front_left', 'front_right'):
                t_wheel = TransformStamped()
                t_wheel.header.stamp = ts
                t_wheel.header.frame_id = f'{ns}/{side}_hinge'
                t_wheel.child_frame_id = f'{ns}/{side}_wheel'
                t_wheel.transform.rotation.w = w_quat[0]
                t_wheel.transform.rotation.x = w_quat[1]
                t_wheel.transform.rotation.y = w_quat[2]
                t_wheel.transform.rotation.z = w_quat[3]
                self.br.sendTransform(t_wheel)


def main(args=None):
    rclpy.init(args=args)
    node = MultiAgentGymBridge()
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
