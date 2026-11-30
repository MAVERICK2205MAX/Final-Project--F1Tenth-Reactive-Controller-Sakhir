"""Publishes clean Start/Finish gate and red 3D static obstacle markers for RViz2."""

import json
import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


class SakhirVisualizerNode(Node):
    """Publishes latched Start/Finish line and static obstacle markers without modifying /map."""

    def __init__(self):
        super().__init__('sakhir_visualizer')

        self.declare_parameter('map_yaml', '')
        self.declare_parameter('centerline_csv', '')
        self.declare_parameter('obstacles_yaml', '')
        self.declare_parameter('show_obstacles', False)
        self.declare_parameter('start_x', -0.026)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_theta', 1.5263)

        self.show_obstacles = bool(self.get_parameter('show_obstacles').value)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/sakhir_track_markers', latched_qos)
        self.create_subscription(String, '/competition_phase', self._phase_cb, latched_qos)
        self._publish_static_markers()
        self.create_timer(3.0, self._publish_static_markers)

    def _phase_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if 'show_obstacles' in data:
            self.show_obstacles = bool(data['show_obstacles'])
            self._publish_static_markers()

    def _publish_static_markers(self) -> None:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()

        markers.markers.extend(self._build_start_finish_markers(now))

        obs_yaml = self.get_parameter('obstacles_yaml').value
        if self.show_obstacles:
            if obs_yaml and os.path.exists(obs_yaml):
                markers.markers.extend(self._build_obstacle_markers(obs_yaml, now))
        else:
            markers.markers.extend(self._build_delete_obstacle_markers(now))

        self.marker_pub.publish(markers)

    @staticmethod
    def _build_delete_obstacle_markers(stamp):
        out = []
        for idx in range(10):
            for ns, base_id in (('static_obstacles', 100), ('static_obstacles_lbl', 200)):
                m = Marker()
                m.header.frame_id = 'map'
                m.header.stamp = stamp
                m.ns = ns
                m.id = base_id + idx
                m.action = Marker.DELETE
                out.append(m)
        return out

    def _build_start_finish_markers(self, stamp):
        sx = float(self.get_parameter('start_x').value)
        sy = float(self.get_parameter('start_y').value)
        sth = float(self.get_parameter('start_theta').value)

        nx, ny = -math.sin(sth), math.cos(sth)
        line = Marker()
        line.header.frame_id = 'map'
        line.header.stamp = stamp
        line.ns = 'start_finish'
        line.id = 10
        line.type = Marker.LINE_LIST
        line.action = Marker.ADD
        line.scale.x = 0.25
        line.color = ColorRGBA(r=1.0, g=0.92, b=0.15, a=1.0)
        line.points = [
            Point(x=sx - 1.15 * nx, y=sy - 1.15 * ny, z=0.04),
            Point(x=sx + 1.15 * nx, y=sy + 1.15 * ny, z=0.04),
        ]

        label = Marker()
        label.header.frame_id = 'map'
        label.header.stamp = stamp
        label.ns = 'start_finish'
        label.id = 11
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = sx + 4.2 * nx
        label.pose.position.y = sy + 4.2 * ny
        label.pose.position.z = 0.8
        label.scale.z = 1.1
        label.color = ColorRGBA(r=0.05, g=0.08, b=0.25, a=1.0)
        label.text = 'START / FINISH'
        return [line, label]

    def _build_obstacle_markers(self, obs_yaml: str, stamp):
        with open(obs_yaml, 'r') as f:
            data = yaml.safe_load(f)
        out = []
        for idx, obs in enumerate(data.get('obstacles', [])):
            cube = Marker()
            cube.header.frame_id = 'map'
            cube.header.stamp = stamp
            cube.ns = 'static_obstacles'
            cube.id = 100 + idx
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose.position.x = float(obs['x'])
            cube.pose.position.y = float(obs['y'])
            cube.pose.position.z = 0.25
            sz = float(obs.get('size_m', 0.45))
            cube.scale.x = sz
            cube.scale.y = sz
            cube.scale.z = 0.50
            cube.color = ColorRGBA(r=1.0, g=0.22, b=0.15, a=0.95)
            out.append(cube)

            lbl = Marker()
            lbl.header.frame_id = 'map'
            lbl.header.stamp = stamp
            lbl.ns = 'static_obstacles_lbl'
            lbl.id = 200 + idx
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = float(obs['x'])
            lbl.pose.position.y = float(obs['y'])
            lbl.pose.position.z = 0.95
            lbl.scale.z = 0.80
            lbl.color = ColorRGBA(r=1.0, g=0.45, b=0.35, a=1.0)
            lbl.text = f'OBS {idx + 1}'
            out.append(lbl)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = SakhirVisualizerNode()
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
