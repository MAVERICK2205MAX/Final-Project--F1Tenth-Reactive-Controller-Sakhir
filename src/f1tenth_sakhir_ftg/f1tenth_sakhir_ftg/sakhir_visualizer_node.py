"""Publishes 3D RViz2 markers for Sakhir track walls, start/finish gate, and static obstacles."""

import csv
import math
import os
import yaml
import numpy as np
from PIL import Image

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class SakhirVisualizerNode(Node):
    """Publishes latched RViz2 track geometry so Sakhir renders cleanly under WSLg."""

    def __init__(self):
        super().__init__('sakhir_visualizer')

        self.declare_parameter('map_yaml', '')
        self.declare_parameter('centerline_csv', '')
        self.declare_parameter('obstacles_yaml', '')
        self.declare_parameter('show_obstacles', False)
        self.declare_parameter('start_x', -0.026)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_theta', 1.5263)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/sakhir_track_markers', latched_qos)
        self._publish_static_markers()
        # Re-publish periodically for late RViz subscribers just in case
        self.create_timer(3.0, self._publish_static_markers)

    def _publish_static_markers(self) -> None:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 1. Track boundary walls extracted from map PNG (guaranteed visible even if Map shader glitches)
        map_yaml = self.get_parameter('map_yaml').value
        if map_yaml and os.path.exists(map_yaml):
            m = self._build_wall_points_marker(map_yaml, now)
            if m is not None:
                markers.markers.append(m)

        # 2. Centerline ribbon
        cl_csv = self.get_parameter('centerline_csv').value
        if cl_csv and os.path.exists(cl_csv):
            markers.markers.append(self._build_centerline_marker(cl_csv, now))

        # 3. Start/Finish line gate
        markers.markers.extend(self._build_start_finish_markers(now))

        # 4. Static Obstacles (Challenge 1)
        if bool(self.get_parameter('show_obstacles').value):
            obs_yaml = self.get_parameter('obstacles_yaml').value
            if obs_yaml and os.path.exists(obs_yaml):
                markers.markers.extend(self._build_obstacle_markers(obs_yaml, now))

        self.marker_pub.publish(markers)

    def _build_wall_points_marker(self, map_yaml: str, stamp):
        with open(map_yaml, 'r') as f:
            meta = yaml.safe_load(f)
        img_path = os.path.join(os.path.dirname(map_yaml), meta['image'])
        if not os.path.exists(img_path):
            return None

        img = np.array(Image.open(img_path).convert('L'))
        h, w = img.shape
        res = float(meta['resolution'])
        ox, oy, _ = meta['origin']

        # Extract dark boundary pixels (downsampled by 2px for crisp 60fps rendering)
        wall_r, wall_c = np.where(img < 100)
        wall_r = wall_r[::2]
        wall_c = wall_c[::2]

        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.ns = 'sakhir_walls'
        m.id = 0
        m.type = Marker.POINTS
        m.action = Marker.ADD
        m.scale.x = res * 2.2
        m.scale.y = res * 2.2
        m.color = ColorRGBA(r=0.88, g=0.90, b=0.95, a=0.95)

        xs = ox + wall_c * res
        ys = oy + (h - 1 - wall_r) * res
        m.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in zip(xs, ys)]
        return m

    def _build_centerline_marker(self, cl_csv: str, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.ns = 'sakhir_centerline'
        m.id = 1
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.08
        m.color = ColorRGBA(r=0.20, g=0.55, b=0.85, a=0.45)

        pts = []
        with open(cl_csv, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                pts.append(Point(x=float(row['x']), y=float(row['y']), z=0.01))
        if pts:
            pts.append(pts[0])
        m.points = pts
        return m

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
        label.pose.position.x = sx - 2.2 * nx
        label.pose.position.y = sy - 2.2 * ny
        label.pose.position.z = 1.2
        label.scale.z = 0.9
        label.color = ColorRGBA(r=1.0, g=0.95, b=0.3, a=1.0)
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
            lbl.scale.z = 0.65
            lbl.color = ColorRGBA(r=1.0, g=0.55, b=0.45, a=1.0)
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
