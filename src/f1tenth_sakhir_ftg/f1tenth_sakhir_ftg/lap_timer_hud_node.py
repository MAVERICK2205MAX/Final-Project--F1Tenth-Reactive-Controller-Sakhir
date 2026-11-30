"""Automatic Multi-Car Lap Counter, Individual Lap-by-Lap Timer, Pairwise Overtake Feed & HUD."""

import csv
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, ColorRGBA, Float64, Int32, Int32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray


class LapTimerHUDNode(Node):
    """Tracks per-car laps, splits, pairwise overtakes, collisions, and renders RViz + Tk HUD."""

    def __init__(self, **kwargs):
        super().__init__('lap_timer_hud', **kwargs)

        self.declare_parameter('student_name', 'ISLAM KAZI MD MAJHARUL')
        self.declare_parameter('student_id', '20251588')
        self.declare_parameter('challenge_title', 'Challenge 1: Static Obstacles (Sakhir)')
        self.declare_parameter('target_laps', 10)
        self.declare_parameter('start_x', -0.026)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_theta', 1.5263)
        self.declare_parameter('min_lap_time', 20.0)
        self.declare_parameter('leave_start_dist', 10.0)
        self.declare_parameter('centerline_csv', '')
        self.declare_parameter('num_agent', 1)
        self.declare_parameter('agent_namespaces', ['ego_racecar'])
        self.declare_parameter('enable_gui_hud', True)

        self.student_name = self.get_parameter('student_name').value
        self.student_id = self.get_parameter('student_id').value
        self.challenge_title = self.get_parameter('challenge_title').value
        self.target_laps = int(self.get_parameter('target_laps').value)
        self.sx = float(self.get_parameter('start_x').value)
        self.sy = float(self.get_parameter('start_y').value)
        self.sth = float(self.get_parameter('start_theta').value)
        self.min_lap_time = float(self.get_parameter('min_lap_time').value)
        self.leave_start_dist = float(self.get_parameter('leave_start_dist').value)
        self.num_agents = int(self.get_parameter('num_agent').value)
        self.namespaces = list(self.get_parameter('agent_namespaces').value)
        self.enable_gui_hud = bool(self.get_parameter('enable_gui_hud').value)

        self.display_names = [
            'EGO' if i == 0 else f'OPP {i}' for i in range(self.num_agents)
        ]

        # Load centerline for accurate progress & pairwise overtake detection
        self.cl_xy = None
        self.cl_s = None
        self.track_length = 441.2
        cl_csv = self.get_parameter('centerline_csv').value
        if cl_csv and os.path.exists(cl_csv):
            pts = []
            with open(cl_csv, 'r') as f:
                for row in csv.DictReader(f):
                    pts.append([float(row['x']), float(row['y'])])
            if len(pts) > 10:
                self.cl_xy = np.asarray(pts, dtype=np.float64)
                diffs = np.hypot(np.diff(self.cl_xy[:, 0]), np.diff(self.cl_xy[:, 1]))
                self.cl_s = np.concatenate([[0.0], np.cumsum(diffs)])
                self.track_length = float(self.cl_s[-1])

        # Per-car telemetry state
        self.lock = threading.Lock()
        self.phase = 1 if self.num_agents == 1 else 2
        self.banner = ''
        self.subscribed_namespaces = set(self.namespaces)
        self._init_telemetry_state_locked()

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.speed_marker_pub = self.create_publisher(Marker, '/ego_speed_marker', 10)
        self.car_labels_pub = self.create_publisher(MarkerArray, '/car_labels', 10)
        self.lap_count_pub = self.create_publisher(Int32, '/lap_count', 10)
        self.lap_summary_pub = self.create_publisher(String, '/ego/lap_summary', 10)
        self.all_done_pub = self.create_publisher(Bool, '/all_laps_done', 10)
        self.all_summary_pub = self.create_publisher(String, '/all_cars_summary', 10)

        self.create_subscription(Float64, '/sim/time', self._sim_time_cb, 10)
        self.create_subscription(Int32MultiArray, '/sim/collisions', self._collisions_cb, 10)
        self.create_subscription(String, '/competition_phase', self._phase_cb, latched_qos)
        for idx, ns in enumerate(self.namespaces):
            self.create_subscription(
                Odometry,
                f'/{ns}/odom',
                lambda msg, agent_idx=idx: self._odom_cb(agent_idx, msg),
                10,
            )

        self.hud_timer = self.create_timer(0.05, self._publish_telemetry)
        self.get_logger().info(
            f'LapTimerHUD started for {self.student_name} ({self.student_id}) | {self.challenge_title}'
        )

    def _init_telemetry_state_locked(self) -> None:
        self.sim_time = 0.0
        self.has_sim_time = False
        self.wall_t0 = time.monotonic()

        self.agent_xy = [(self.sx, self.sy)] * self.num_agents
        self.agent_speeds = [0.0] * self.num_agents
        self.prev_proj = [0.0] * self.num_agents
        self.has_odom = [False] * self.num_agents
        self.left_start = [False] * self.num_agents
        self.lap_start_time = [0.0] * self.num_agents
        self.lap_times: list[list[float]] = [[] for _ in range(self.num_agents)]

        self.collision_counts = [0] * self.num_agents
        self.in_collision_prev = [False] * self.num_agents

        self.agent_s = [0.0] * self.num_agents
        self.agent_wrap_laps = [0] * self.num_agents
        self.agent_prev_s = [0.0] * self.num_agents
        self.pairwise_initialized = False
        self.ahead_matrix = [[False] * self.num_agents for _ in range(self.num_agents)]
        self.overtakes_by = [0] * self.num_agents
        self.overtake_events: list[str] = []

    def _phase_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        phase_val = data.get('phase')
        new_subs: list[tuple[int, str]] = []
        with self.lock:
            if 'banner' in data:
                self.banner = str(data['banner'])
            if 'title' in data:
                self.challenge_title = str(data['title'])

            if phase_val in (1, 2):
                new_ns = list(data.get('agent_namespaces', ['ego_racecar'] if phase_val == 1 else ['ego_racecar', 'opp1', 'opp2', 'opp3']))
                self.phase = int(phase_val)
                self.num_agents = len(new_ns)
                self.namespaces = new_ns
                self.display_names = ['EGO' if i == 0 else f'OPP {i}' for i in range(self.num_agents)]
                if 'target_laps' in data:
                    self.target_laps = int(data['target_laps'])
                if 'banner' not in data:
                    self.banner = ''
                self._init_telemetry_state_locked()
                for idx, ns in enumerate(self.namespaces):
                    if ns not in self.subscribed_namespaces:
                        self.subscribed_namespaces.add(ns)
                        new_subs.append((idx, ns))

        for idx, ns in new_subs:
            self.create_subscription(
                Odometry,
                f'/{ns}/odom',
                lambda m, agent_idx=idx: self._odom_cb(agent_idx, m),
                10,
            )
            self.get_logger().info(f'Phase switch subscribed to /{ns}/odom')

        if phase_val in (1, 2):
            self.get_logger().info(
                f'Switched LapTimerHUD to Phase {phase_val} ({self.num_agents} agent(s)): {self.challenge_title}'
            )

    def _now_race_time(self) -> float:
        if self.has_sim_time:
            return self.sim_time
        return time.monotonic() - self.wall_t0

    def _sim_time_cb(self, msg: Float64) -> None:
        self.sim_time = float(msg.data)
        self.has_sim_time = True

    def _collisions_cb(self, msg: Int32MultiArray) -> None:
        data = list(msg.data)
        with self.lock:
            for idx in range(min(self.num_agents, len(data))):
                col = data[idx] > 0
                if col and not self.in_collision_prev[idx]:
                    self.collision_counts[idx] += 1
                    self.get_logger().error(
                        f'{self.display_names[idx]} COLLISION! Total: {self.collision_counts[idx]}'
                    )
                self.in_collision_prev[idx] = col

    def _compute_s(self, x: float, y: float) -> float:
        if self.cl_xy is None:
            return 0.0
        d2 = (self.cl_xy[:, 0] - x) ** 2 + (self.cl_xy[:, 1] - y) ** 2
        return float(self.cl_s[int(np.argmin(d2))])

    def _odom_cb(self, agent_idx: int, msg: Odometry) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        vx = float(msg.twist.twist.linear.x)
        t_now = self._now_race_time()

        with self.lock:
            if agent_idx >= self.num_agents:
                return
            is_first_odom = not self.has_odom[agent_idx]
            self.agent_xy[agent_idx] = (x, y)
            self.agent_speeds[agent_idx] = vx

            # Track unwrapped centerline progress for every car
            if self.cl_xy is not None:
                s_cur = self._compute_s(x, y)
                if is_first_odom:
                    self.agent_prev_s[agent_idx] = s_cur
                    self.agent_s[agent_idx] = s_cur
                else:
                    s_prev = self.agent_prev_s[agent_idx]
                    if s_prev > 0.75 * self.track_length and s_cur < 0.25 * self.track_length:
                        self.agent_wrap_laps[agent_idx] += 1
                    elif s_prev < 0.25 * self.track_length and s_cur > 0.75 * self.track_length:
                        self.agent_wrap_laps[agent_idx] = max(0, self.agent_wrap_laps[agent_idx] - 1)
                    self.agent_prev_s[agent_idx] = s_cur
                    self.agent_s[agent_idx] = self.agent_wrap_laps[agent_idx] * self.track_length + s_cur

            # Individual Start/Finish crossing detection for EACH car
            dx = x - self.sx
            dy = y - self.sy
            s_proj = dx * math.cos(self.sth) + dy * math.sin(self.sth)
            lat = abs(-dx * math.sin(self.sth) + dy * math.cos(self.sth))
            if is_first_odom:
                self.prev_proj[agent_idx] = s_proj
                self.has_odom[agent_idx] = True

            # Initialize pairwise starting grid ordering once all cars report odom
            if self.num_agents > 1 and self.cl_xy is not None:
                if not self.pairwise_initialized and all(self.has_odom):
                    for i in range(self.num_agents):
                        for j in range(self.num_agents):
                            if i != j:
                                self.ahead_matrix[i][j] = self.agent_s[i] > self.agent_s[j]
                    self.pairwise_initialized = True
                elif self.pairwise_initialized:
                    for i in range(self.num_agents):
                        for j in range(self.num_agents):
                            if i == j:
                                continue
                            if not self.ahead_matrix[i][j] and self.agent_s[i] > (self.agent_s[j] + 2.5):
                                self.ahead_matrix[i][j] = True
                                self.overtakes_by[i] += 1
                                lap_num = len(self.lap_times[i]) + 1
                                evt = f"[{t_now:6.1f}s] {self.display_names[i]} overtook {self.display_names[j]} (Lap {lap_num})"
                                self.overtake_events.append(evt)
                                if len(self.overtake_events) > 40:
                                    self.overtake_events = self.overtake_events[-40:]
                                self.get_logger().info(f'OVERTAKE: {evt}')
                            elif self.ahead_matrix[i][j] and self.agent_s[i] < (self.agent_s[j] - 2.5):
                                self.ahead_matrix[i][j] = False

            if math.hypot(dx, dy) > self.leave_start_dist:
                self.left_start[agent_idx] = True

            if self.left_start[agent_idx] and lat < 2.2 and self.prev_proj[agent_idx] < 0.0 <= s_proj:
                lap_dt = t_now - self.lap_start_time[agent_idx]
                if lap_dt >= self.min_lap_time:
                    self.lap_times[agent_idx].append(lap_dt)
                    self.lap_start_time[agent_idx] = t_now
                    self.left_start[agent_idx] = False
                    best = min(self.lap_times[agent_idx])
                    lap_n = len(self.lap_times[agent_idx])
                    self.get_logger().info(
                        f'=== [{self.display_names[agent_idx]}] LAP {lap_n}/{self.target_laps}: '
                        f'{lap_dt:.2f}s | BEST: {best:.2f}s | COL: {self.collision_counts[agent_idx]} ==='
                    )
                    if agent_idx == 0:
                        lm = Int32()
                        lm.data = int(lap_n)
                        self.lap_count_pub.publish(lm)
            self.prev_proj[agent_idx] = s_proj

    def get_snapshot(self) -> dict:
        with self.lock:
            t_now = self._now_race_time()
            # Compute race rank for each car by unwrapped centerline progress
            order = sorted(range(self.num_agents), key=lambda idx: self.agent_s[idx], reverse=True)
            ranks = [1] * self.num_agents
            for pos_idx, car_idx in enumerate(order):
                ranks[car_idx] = pos_idx + 1

            cars = []
            for idx in range(self.num_agents):
                completed = list(self.lap_times[idx])
                fastest = min(completed) if completed else None
                cur_lap_elapsed = max(0.0, t_now - self.lap_start_time[idx])
                cars.append({
                    'name': self.display_names[idx],
                    'namespace': self.namespaces[idx],
                    'current_lap': min(self.target_laps, len(completed) + 1),
                    'completed_count': len(completed),
                    'current_lap_time': cur_lap_elapsed,
                    'lap_times': completed,
                    'fastest_lap': fastest,
                    'speed': self.agent_speeds[idx],
                    'collisions': self.collision_counts[idx],
                    'overtakes': self.overtakes_by[idx],
                    'rank': ranks[idx],
                    'x': self.agent_xy[idx][0],
                    'y': self.agent_xy[idx][1],
                })

            ego = cars[0]
            return {
                'race_time': t_now,
                'phase': self.phase,
                'num_agents': self.num_agents,
                'challenge_title': self.challenge_title,
                'banner': self.banner,
                'cars': cars,
                'total_collisions': sum(self.collision_counts),
                'overtake_events': list(self.overtake_events),
                # Compatibility summary fields
                'current_lap': ego['current_lap'],
                'completed_count': ego['completed_count'],
                'current_lap_time': ego['current_lap_time'],
                'lap_times': ego['lap_times'],
                'fastest_lap': ego['fastest_lap'],
                'speed': ego['speed'],
                'ego_collisions': ego['collisions'],
                'any_collisions': sum(self.collision_counts),
                'overtakes': ego['overtakes'],
                'rank': ego['rank'],
                'x': ego['x'],
                'y': ego['y'],
            }

    def _publish_telemetry(self) -> None:
        snap = self.get_snapshot()
        stamp = self.get_clock().now().to_msg()
        ego_snap = snap['cars'][0]

        # Lightweight live speedometer attached to ego_racecar/base_link
        ego_v = float(ego_snap['speed'])
        if ego_v >= 9.0:
            spd_color = ColorRGBA(r=0.05, g=0.20, b=0.65, a=1.0)  # Navy Blue (fast)
        elif ego_v >= 6.0:
            spd_color = ColorRGBA(r=0.85, g=0.40, b=0.0, a=1.0)   # Dark Orange (medium)
        else:
            spd_color = ColorRGBA(r=0.82, g=0.08, b=0.12, a=1.0)  # Crimson Red (slow/cornering)

        spd_m = Marker()
        spd_m.header.frame_id = 'map'
        spd_m.header.stamp = stamp
        spd_m.ns = 'ego_speedometer'
        spd_m.id = 0
        spd_m.type = Marker.TEXT_VIEW_FACING
        spd_m.action = Marker.ADD
        spd_m.pose.position.x = float(ego_snap['x']) - 2.2
        spd_m.pose.position.y = float(ego_snap['y'])
        spd_m.pose.position.z = 1.50
        spd_m.scale.z = 0.72
        spd_m.color = spd_color
        spd_m.text = f"{ego_v:.2f} m/s"
        self.speed_marker_pub.publish(spd_m)

        # Tiny clean robot tags in Challenge 2 (R1 blue, R2 orange, R3 green)
        lbls = MarkerArray()
        if self.num_agents > 1:
            tag_colors = [
                ColorRGBA(r=1.0, g=0.25, b=0.20, a=1.0),
                ColorRGBA(r=0.25, g=0.65, b=1.0, a=1.0),
                ColorRGBA(r=1.0, g=0.60, b=0.15, a=1.0),
                ColorRGBA(r=0.25, g=0.92, b=0.45, a=1.0),
            ]
            for idx, c_snap in enumerate(snap['cars']):
                if idx == 0:
                    continue  # ego already displays live speedometer
                tm = Marker()
                tm.header.frame_id = 'map'
                tm.header.stamp = stamp
                tm.ns = 'car_labels'
                tm.id = idx
                tm.type = Marker.TEXT_VIEW_FACING
                tm.action = Marker.ADD
                tm.pose.position.x = float(c_snap['x']) - 2.0
                tm.pose.position.y = float(c_snap['y'])
                tm.pose.position.z = 1.50
                tm.scale.z = 0.70
                tm.color = tag_colors[idx % len(tag_colors)]
                tm.text = f'R{idx}'
                lbls.markers.append(tm)
        else:
            for idx in range(1, 4):
                dm = Marker()
                dm.header.frame_id = 'map'
                dm.header.stamp = stamp
                dm.ns = 'car_labels'
                dm.id = idx
                dm.action = Marker.DELETE
                lbls.markers.append(dm)
        self.car_labels_pub.publish(lbls)

        lap_msg = Int32()
        lap_msg.data = int(ego_snap['completed_count'])
        self.lap_count_pub.publish(lap_msg)

        sum_msg = String()
        sum_msg.data = json.dumps({
            'completed_laps': int(ego_snap['completed_count']),
            'lap_times': [round(float(t), 4) for t in ego_snap['lap_times']],
            'fastest_lap': round(float(ego_snap['fastest_lap']), 4) if ego_snap['fastest_lap'] is not None else None,
            'total_elapsed': round(float(sum(ego_snap['lap_times'])), 4) if ego_snap['lap_times'] else round(float(snap['race_time']), 4),
            'race_time': round(float(snap['race_time']), 4),
            'collisions': int(ego_snap['collisions']),
        })
        self.lap_summary_pub.publish(sum_msg)

        all_done = all(c['completed_count'] >= self.target_laps for c in snap['cars'])
        done_msg = Bool()
        done_msg.data = bool(all_done)
        self.all_done_pub.publish(done_msg)

        all_sum = String()
        all_sum.data = json.dumps({
            'all_done': bool(all_done),
            'race_time': round(float(snap['race_time']), 4),
            'total_collisions': int(snap['total_collisions']),
            'ego_overtakes': int(ego_snap['overtakes']),
            'cars': [
                {
                    'name': 'EGO' if i == 0 else f'R{i}',
                    'namespace': c['namespace'],
                    'completed_laps': int(c['completed_count']),
                    'lap_times': [round(float(t), 4) for t in c['lap_times']],
                    'fastest_lap': round(float(c['fastest_lap']), 4) if c['fastest_lap'] is not None else None,
                    'collisions': int(c['collisions']),
                    'overtakes': int(c['overtakes']),
                }
                for i, c in enumerate(snap['cars'])
            ],
        })
        self.all_summary_pub.publish(all_sum)


def run_with_tk_hud(node: LapTimerHUDNode) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title('F1TENTH Sakhir Telemetry HUD')
    root.configure(bg='#0d1117')
    root.resizable(True, True)
    try:
        root.attributes('-topmost', True)
    except Exception:
        pass

    init_multi = node.num_agents > 1
    root.geometry('350x405+15+15' if init_multi else '320x345+15+15')

    tk.Label(
        root,
        text=f"{node.student_name}  ({node.student_id})",
        font=('DejaVu Sans', 9, 'bold'),
        fg='#58a6ff',
        bg='#0d1117',
    ).pack(pady=(6, 0))

    title_var = tk.StringVar(value=f"Track: Sakhir  |  {node.challenge_title}")
    tk.Label(
        root,
        textvariable=title_var,
        font=('DejaVu Sans', 8, 'bold'),
        fg='#8b949e',
        bg='#0d1117',
    ).pack(pady=(0, 3))

    banner_var = tk.StringVar(value='')
    banner_lbl = tk.Label(
        root,
        textvariable=banner_var,
        font=('DejaVu Sans', 9, 'bold'),
        fg='#0d1117',
        bg='#d29922',
        wraplength=330,
        pady=3,
        padx=4,
    )

    lap_var = tk.StringVar(value=f'LAP 1/{node.target_laps}')
    time_var = tk.StringVar(value='00.00s')
    best_var = tk.StringVar(value='FASTEST: --.-- s')
    status_var = tk.StringVar(value='COL: 0  |  SPEED: 0.00 m/s')
    opp_var = tk.StringVar(value='R1: 0/10  |  R2: 0/10  |  R3: 0/10')

    top_row = tk.Frame(root, bg='#161b22', padx=8, pady=5)
    top_row.pack(fill='x', padx=8, pady=(0, 4))
    tk.Label(
        top_row, textvariable=lap_var, font=('DejaVu Sans', 15, 'bold'),
        fg='#f0f6fc', bg='#161b22', anchor='w'
    ).pack(side='left')
    tk.Label(
        top_row, textvariable=time_var, font=('DejaVu Sans Mono', 15, 'bold'),
        fg='#3fb950', bg='#161b22', anchor='e'
    ).pack(side='right')

    tk.Label(
        root, textvariable=best_var, font=('DejaVu Sans Mono', 10, 'bold'),
        fg='#d29922', bg='#0d1117'
    ).pack(pady=(1, 1))
    status_lbl = tk.Label(
        root, textvariable=status_var, font=('DejaVu Sans Mono', 10, 'bold'),
        fg='#3fb950', bg='#161b22', pady=3
    )
    status_lbl.pack(fill='x', padx=8, pady=(2, 3))

    opp_lbl = tk.Label(
        root, textvariable=opp_var, font=('DejaVu Sans Mono', 9, 'bold'),
        fg='#79c0ff', bg='#161b22', pady=3
    )
    if init_multi:
        opp_lbl.pack(fill='x', padx=8, pady=(0, 3))

    grid_hdr = tk.Label(
        root,
        text='EGO COMPLETED LAPS (1-10)' if init_multi else 'LAP TIMES (1-10)',
        font=('DejaVu Sans', 8, 'bold'),
        fg='#8b949e',
        bg='#0d1117',
    )
    grid_hdr.pack(pady=(2, 2))

    grid_frame = tk.Frame(root, bg='#161b22', padx=6, pady=5)
    grid_frame.pack(fill='both', expand=True, padx=8, pady=(0, 6))
    grid_frame.columnconfigure(0, weight=1)
    grid_frame.columnconfigure(1, weight=1)

    lap_vars = []
    lap_labels = []
    for i in range(node.target_laps):
        col = 0 if i < 5 else 1
        row = i if i < 5 else i - 5
        v = tk.StringVar(value=f'L{i + 1:2d}:  --.--s')
        lbl = tk.Label(
            grid_frame, textvariable=v, font=('DejaVu Sans Mono', 9),
            fg='#c9d1d9', bg='#161b22', anchor='w', padx=4, pady=1
        )
        lbl.grid(row=row, column=col, sticky='ew')
        lap_vars.append(v)
        lap_labels.append(lbl)

    layout_state = {'multi': init_multi, 'banner': False}

    def tick():
        if not rclpy.ok():
            root.destroy()
            return
        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=0.0)
        snap = node.get_snapshot()
        cars = snap['cars']
        ego = cars[0]
        is_multi = snap['num_agents'] > 1
        banner = snap.get('banner', '')
        has_banner = bool(banner)

        title_var.set(f"Track: Sakhir  |  {snap['challenge_title']}")

        if has_banner != layout_state['banner'] or is_multi != layout_state['multi']:
            layout_state['banner'] = has_banner
            layout_state['multi'] = is_multi
            if has_banner:
                banner_var.set(banner)
                is_complete = 'COMPLETE - 0 COLLISIONS' in banner
                banner_lbl.configure(bg='#3fb950' if is_complete else '#d29922')
                banner_lbl.pack(fill='x', padx=8, pady=(0, 4), before=top_row)
            else:
                banner_lbl.pack_forget()
            if is_multi:
                opp_lbl.pack(fill='x', padx=8, pady=(0, 3), before=grid_hdr)
                grid_hdr.configure(text='EGO COMPLETED LAPS (1-10)')
            else:
                opp_lbl.pack_forget()
                grid_hdr.configure(text='LAP TIMES (1-10)')
            h = 345 + (55 if is_multi else 0) + (38 if has_banner else 0)
            w = 350 if (is_multi or has_banner) else 320
            root.geometry(f'{w}x{h}+15+15')
        elif has_banner:
            banner_var.set(banner)

        done_n = ego['completed_count']
        if is_multi:
            all_done = all(c['completed_count'] >= node.target_laps for c in cars)
            if all_done:
                lap_var.set('ALL 4 DONE')
            elif done_n >= node.target_laps:
                lap_var.set(f"EGO DONE ({done_n}/{node.target_laps})")
            else:
                lap_var.set(f"EGO LAP {ego['current_lap']}/{node.target_laps}")

            best_s = f"{ego['fastest_lap']:.2f}s" if ego['fastest_lap'] is not None else '--.--s'
            best_var.set(f"FASTEST: {best_s}  |  OVERTAKES: {ego['overtakes']}")
            status_var.set(f"SPEED: {ego['speed']:.2f} m/s  |  TOTAL COL: {snap['total_collisions']}")
            status_lbl.configure(fg='#f85149' if snap['total_collisions'] > 0 else '#3fb950')
            opp_parts = [f"R{i}: {cars[i]['completed_count']}/{node.target_laps}" for i in range(1, len(cars))]
            opp_var.set('  |  '.join(opp_parts))
        else:
            lap_var.set(
                f"DONE {done_n}/{node.target_laps}"
                if done_n >= node.target_laps
                else f"LAP {ego['current_lap']}/{node.target_laps}"
            )
            best_var.set(
                f"FASTEST LAP: {ego['fastest_lap']:.2f} s"
                if ego['fastest_lap'] is not None
                else 'FASTEST: --.-- s'
            )
            status_var.set(f"COL: {ego['collisions']}  |  SPEED: {ego['speed']:.2f} m/s")
            status_lbl.configure(fg='#f85149' if ego['collisions'] > 0 else '#3fb950')

        time_var.set(f"{ego['current_lap_time']:05.2f}s")

        best_t = min(ego['lap_times']) if ego['lap_times'] else None
        for idx in range(node.target_laps):
            if idx < len(ego['lap_times']):
                lt = ego['lap_times'][idx]
                is_best = best_t is not None and abs(lt - best_t) < 1e-6
                lap_vars[idx].set(f"L{idx + 1:2d}: {lt:6.2f}s{'*' if is_best else ' '}")
                lap_labels[idx].configure(fg='#3fb950' if is_best else '#e6edf3')
            else:
                lap_vars[idx].set(f"L{idx + 1:2d}:  --.--s")
                lap_labels[idx].configure(fg='#6e7681')

        root.after(40, tick)

    root.after(40, tick)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = LapTimerHUDNode()
    try:
        if node.enable_gui_hud and os.environ.get('DISPLAY'):
            run_with_tk_hud(node)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
