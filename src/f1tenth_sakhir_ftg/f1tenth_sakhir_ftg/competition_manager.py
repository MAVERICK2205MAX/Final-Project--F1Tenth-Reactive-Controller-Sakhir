"""Orchestrates unified back-to-back Phase 1 (Static) -> Phase 2 (Dynamic) execution."""

import json
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32, String


class CompetitionManagerNode(Node):
    """Manages Phase 1 -> 3s transition -> Phase 2 inside one persistent RViz + HUD session."""

    def __init__(self):
        super().__init__('competition_manager')

        self.declare_parameter('target_laps', 10)
        self.declare_parameter('sim_speed_multiplier_p1', 2.3)
        self.declare_parameter('sim_speed_multiplier_p2', 2.0)
        self.declare_parameter('transition_delay_sec', 3.0)
        self.declare_parameter(
            'phase1_csv_path',
            os.path.expanduser('~/f1tenth_final/sakhir_lap_report_phase1.csv'),
        )
        self.declare_parameter(
            'phase2_csv_path',
            os.path.expanduser('~/f1tenth_final/sakhir_lap_report_phase2.csv'),
        )

        self.target_laps = int(self.get_parameter('target_laps').value)
        self.p1_mult = float(self.get_parameter('sim_speed_multiplier_p1').value)
        self.p2_mult = float(self.get_parameter('sim_speed_multiplier_p2').value)
        self.transition_delay = float(self.get_parameter('transition_delay_sec').value)
        self.phase1_csv = str(self.get_parameter('phase1_csv_path').value)
        self.phase2_csv = str(self.get_parameter('phase2_csv_path').value)

        self.pkg_share = get_package_share_directory('f1tenth_sakhir_ftg')

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.phase_pub = self.create_publisher(String, '/competition_phase', latched_qos)

        self.state = 'PHASE1_RUNNING'
        self.phase_start_wall = time.monotonic()
        self.done_detected_wall: float | None = None
        self.transition_start_wall: float | None = None
        self.ego_lap_count = 0
        self.ego_speed = 0.0
        self.p1_collisions = 0
        self.p2_collisions = 0
        self.all_done = False
        self.active_procs: list[subprocess.Popen] = []

        self.create_subscription(Int32, '/lap_count', self._lap_cb, 10)
        self.create_subscription(Odometry, '/ego_racecar/odom', self._ego_odom_cb, 10)
        self.create_subscription(String, '/ego/lap_summary', self._ego_summary_cb, 10)
        self.create_subscription(Bool, '/all_laps_done', self._all_done_cb, 10)
        self.create_subscription(String, '/all_cars_summary', self._all_summary_cb, 10)

        self.timer = self.create_timer(0.2, self._tick)
        self._start_phase1()

    def _lap_cb(self, msg: Int32) -> None:
        self.ego_lap_count = int(msg.data)

    def _ego_odom_cb(self, msg: Odometry) -> None:
        self.ego_speed = float(msg.twist.twist.linear.x)

    def _ego_summary_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if self.state in ('PHASE1_RUNNING', 'PHASE1_STOPPING'):
                self.p1_collisions = int(data.get('collisions', 0))
        except Exception:
            pass

    def _all_done_cb(self, msg: Bool) -> None:
        if self.state == 'PHASE2_RUNNING' and (time.monotonic() - self.phase_start_wall) > 3.0:
            self.all_done = bool(msg.data)

    def _all_summary_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if self.state in ('PHASE2_RUNNING', 'PHASE2_STOPPING'):
                self.p2_collisions = int(data.get('total_collisions', 0))
        except Exception:
            pass

    def _publish_phase(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.phase_pub.publish(m)

    def _spawn(self, cmd: list[str], name: str) -> None:
        self.get_logger().info(f'Launching {name}: {" ".join(cmd)}')
        proc = subprocess.Popen(cmd, start_new_session=True)
        self.active_procs.append(proc)

    def stop_active_procs(self) -> None:
        for proc in self.active_procs:
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 4.0
        for proc in self.active_procs:
            remaining = max(0.1, deadline - time.monotonic())
            if proc.poll() is None:
                try:
                    proc.wait(timeout=remaining)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        self.active_procs.clear()

    def _start_phase1(self) -> None:
        config_yaml = os.path.join(self.pkg_share, 'config', 'challenge1_static.yaml')
        ftg_yaml = os.path.join(self.pkg_share, 'config', 'ftg_params.yaml')
        map_base = os.path.join(self.pkg_share, 'maps', 'Sakhir_obs_map')
        map_yaml = map_base + '.yaml'

        self.ego_lap_count = 0
        self.done_detected_wall = None
        self.phase_start_wall = time.monotonic()
        self.state = 'PHASE1_RUNNING'

        self._publish_phase({
            'phase': 1,
            'title': 'Phase 1: Static Obstacles (Sakhir)',
            'agent_namespaces': ['ego_racecar'],
            'show_obstacles': True,
            'target_laps': self.target_laps,
            'banner': '',
        })

        self._spawn([
            'ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
            '-r', '__node:=map_server',
            '-p', f'yaml_filename:={map_yaml}',
            '-p', 'topic:=map',
            '-p', 'frame_id:=map',
            '-p', 'use_sim_time:=false',
        ], 'phase1_map_server')
        self._spawn([
            'ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args',
            '-r', '__node:=lifecycle_manager_localization',
            '-p', 'use_sim_time:=false',
            '-p', 'autostart:=true',
            '-p', 'node_names:=[map_server]',
        ], 'phase1_lifecycle_manager')
        self._spawn([
            'ros2', 'run', 'f1tenth_sakhir_ftg', 'multi_agent_gym_bridge', '--ros-args',
            '-r', '__node:=multi_agent_gym_bridge',
            '--params-file', config_yaml,
            '-p', f'map_path:={map_base}',
            '-p', 'sim_steps_per_tick:=1',
            '-p', f'sim_speed_multiplier:={self.p1_mult}',
        ], 'phase1_gym_bridge')
        self._spawn([
            'ros2', 'run', 'f1tenth_sakhir_ftg', 'ftg_controller', '--ros-args',
            '-r', '__node:=ftg_controller_ego',
            '--params-file', config_yaml,
            '--params-file', ftg_yaml,
            '-p', f'target_laps:={self.target_laps}',
            '-p', 'wait_for_all_agents:=false',
            '-p', 'report_summary:=true',
            '-p', 'shutdown_on_finish:=false',
            '-p', f'csv_report_path:={self.phase1_csv}',
        ], 'phase1_ftg_ego')
        self.get_logger().info('=== PHASE 1 STARTED: Static Obstacles (Sakhir) ===')

    def _start_phase2(self) -> None:
        config_yaml = os.path.join(self.pkg_share, 'config', 'challenge2_dynamic.yaml')
        ftg_yaml = os.path.join(self.pkg_share, 'config', 'ftg_params.yaml')
        map_base = os.path.join(self.pkg_share, 'maps', 'Sakhir_map')
        map_yaml = map_base + '.yaml'

        self.stop_active_procs()
        time.sleep(0.4)

        self.all_done = False
        self.ego_lap_count = 0
        self.done_detected_wall = None
        self.phase_start_wall = time.monotonic()
        self.state = 'PHASE2_RUNNING'

        self._publish_phase({
            'phase': 2,
            'title': 'Phase 2: Dynamic Obstacles (4 Robots)',
            'agent_namespaces': ['ego_racecar', 'opp1', 'opp2', 'opp3'],
            'show_obstacles': False,
            'target_laps': self.target_laps,
            'banner': '',
        })
        time.sleep(0.2)

        self._spawn([
            'ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
            '-r', '__node:=map_server',
            '-p', f'yaml_filename:={map_yaml}',
            '-p', 'topic:=map',
            '-p', 'frame_id:=map',
            '-p', 'use_sim_time:=false',
        ], 'phase2_map_server')
        self._spawn([
            'ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args',
            '-r', '__node:=lifecycle_manager_localization',
            '-p', 'use_sim_time:=false',
            '-p', 'autostart:=true',
            '-p', 'node_names:=[map_server]',
        ], 'phase2_lifecycle_manager')
        self._spawn([
            'ros2', 'run', 'f1tenth_sakhir_ftg', 'multi_agent_gym_bridge', '--ros-args',
            '-r', '__node:=multi_agent_gym_bridge',
            '--params-file', config_yaml,
            '-p', f'map_path:={map_base}',
            '-p', 'sim_steps_per_tick:=1',
            '-p', f'sim_speed_multiplier:={self.p2_mult}',
        ], 'phase2_gym_bridge')
        self._spawn([
            'ros2', 'run', 'f1tenth_sakhir_ftg', 'ftg_controller', '--ros-args',
            '-r', '__node:=ftg_controller_ego',
            '--params-file', ftg_yaml,
            '--params-file', config_yaml,
            '-p', f'target_laps:={self.target_laps}',
            '-p', 'wait_for_all_agents:=true',
            '-p', 'report_summary:=true',
            '-p', 'shutdown_on_finish:=false',
            '-p', f'csv_report_path:={self.phase2_csv}',
        ], 'phase2_ftg_ego')
        for opp in ('opp1', 'opp2', 'opp3'):
            self._spawn([
                'ros2', 'run', 'f1tenth_sakhir_ftg', 'ftg_controller', '--ros-args',
                '-r', f'__node:=ftg_controller_{opp}',
                '--params-file', config_yaml,
                '-p', f'target_laps:={self.target_laps}',
                '-p', 'wait_for_all_agents:=true',
                '-p', 'shutdown_on_finish:=false',
            ], f'phase2_ftg_{opp}')
        self.get_logger().info('=== PHASE 2 STARTED: 4-Robot Dynamic Overtaking ===')

    def _tick(self) -> None:
        now = time.monotonic()
        if self.state == 'PHASE1_RUNNING':
            if (now - self.phase_start_wall) > 5.0 and self.ego_lap_count >= self.target_laps:
                if self.done_detected_wall is None:
                    self.done_detected_wall = now
                    self.get_logger().info('Phase 1 target laps reached; waiting for clean auto-stop & CSV save...')
                elif (now - self.done_detected_wall) >= 2.5 and abs(self.ego_speed) < 0.15:
                    self.state = 'TRANSITIONING'
                    self.transition_start_wall = now
                    self._publish_phase({
                        'phase': 'transition',
                        'banner': 'PHASE 1 COMPLETE -> STARTING PHASE 2: 4-ROBOT OVERTAKING',
                    })
                    self.get_logger().info(
                        '=== PHASE 1 COMPLETE -> STARTING PHASE 2: 4-ROBOT OVERTAKING ==='
                    )
        elif self.state == 'TRANSITIONING':
            if self.transition_start_wall is not None and (now - self.transition_start_wall) >= self.transition_delay:
                self._start_phase2()
        elif self.state == 'PHASE2_RUNNING':
            if self.all_done:
                if self.done_detected_wall is None:
                    self.done_detected_wall = now
                    self.get_logger().info('Phase 2 all 4 cars finished; waiting for simultaneous stop & CSV save...')
                elif (now - self.done_detected_wall) >= 2.5 and abs(self.ego_speed) < 0.15:
                    self.state = 'COMPLETE'
                    total_col = self.p1_collisions + self.p2_collisions
                    banner = (
                        'ALL CHALLENGES COMPLETE - 0 COLLISIONS'
                        if total_col == 0
                        else f'ALL CHALLENGES COMPLETE ({total_col} COLLISIONS)'
                    )
                    self._publish_phase({'phase': 'complete', 'banner': banner})
                    self.get_logger().info(f'=== {banner} ===')


def main(args=None):
    rclpy.init(args=args)
    node = CompetitionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_active_procs()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
