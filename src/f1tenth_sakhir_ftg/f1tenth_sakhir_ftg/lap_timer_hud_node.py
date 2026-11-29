"""Automatic Multi-Car Lap Counter, Individual Lap-by-Lap Timer, Pairwise Overtake Feed & HUD."""

import csv
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import ColorRGBA, Float64, Int32MultiArray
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

        # Per-car collision counters
        self.collision_counts = [0] * self.num_agents
        self.in_collision_prev = [False] * self.num_agents

        # Centerline progress & pairwise overtake tracking
        self.agent_s = [0.0] * self.num_agents
        self.agent_wrap_laps = [0] * self.num_agents
        self.agent_prev_s = [0.0] * self.num_agents
        self.pairwise_initialized = False
        self.ahead_matrix = [[False] * self.num_agents for _ in range(self.num_agents)]
        self.overtakes_by = [0] * self.num_agents
        self.overtake_events: list[str] = []

        # Ego path trail
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'
        self.last_path_xy = None

        self.hud_marker_pub = self.create_publisher(MarkerArray, '/hud_markers', 10)
        self.path_pub = self.create_publisher(Path, '/ego_path', 10)

        self.create_subscription(Float64, '/sim/time', self._sim_time_cb, 10)
        self.create_subscription(Int32MultiArray, '/sim/collisions', self._collisions_cb, 10)
        for idx, ns in enumerate(self.namespaces):
            self.create_subscription(
                Odometry,
                f'/{ns}/odom',
                lambda msg, agent_idx=idx: self._odom_cb(agent_idx, msg),
                10,
            )

        self.hud_timer = self.create_timer(0.1, self._publish_rviz_hud)
        self.get_logger().info(
            f'LapTimerHUD started for {self.student_name} ({self.student_id}) | {self.challenge_title}'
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
            self.prev_proj[agent_idx] = s_proj

            # Ego path trail with jump guard
            # Only accumulate path after the car has left the start area (avoids teleport artifacts)
            if agent_idx == 0 and self.left_start[0]:
                jump_dist = (
                    0.0
                    if self.last_path_xy is None
                    else math.hypot(x - self.last_path_xy[0], y - self.last_path_xy[1])
                )
                # Teleport / reset detected: clear entire trail to avoid cyan streak artifacts
                if jump_dist > 1.8:
                    self.path_msg.poses.clear()
                    self.last_path_xy = None
                if self.last_path_xy is None or jump_dist >= 0.25:
                    ps = PoseStamped()
                    ps.header = msg.header
                    ps.pose = msg.pose.pose
                    # Sanity-check pose coordinates are non-zero / non-NaN before appending
                    if math.isfinite(x) and math.isfinite(y) and (abs(x) + abs(y)) > 0.01:
                        self.path_msg.poses.append(ps)
                        # Cap trail at 500 poses; Line Display handles disconnected segs cleanly
                        if len(self.path_msg.poses) > 500:
                            self.path_msg.poses = self.path_msg.poses[-500:]
                        self.last_path_xy = (x, y)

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

    def _publish_rviz_hud(self) -> None:
        snap = self.get_snapshot()
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        beacon_palette = [
            ColorRGBA(r=0.15, g=0.60, b=1.0, a=0.95),
            ColorRGBA(r=1.0, g=0.35, b=0.15, a=0.95),
            ColorRGBA(r=0.15, g=0.90, b=0.45, a=0.95),
            ColorRGBA(r=1.0, g=0.85, b=0.15, a=0.95),
        ]

        for idx, car in enumerate(snap['cars']):
            col = beacon_palette[idx % len(beacon_palette)]
            dot = Marker()
            dot.header.frame_id = 'map'
            dot.header.stamp = stamp
            dot.ns = 'car_beacons'
            dot.id = 10 + idx
            dot.type = Marker.SPHERE
            dot.action = Marker.ADD
            dot.pose.position.x = float(car['x'])
            dot.pose.position.y = float(car['y'])
            dot.pose.position.z = 0.45
            dot.scale.x = 1.35 if idx == 0 else 1.15
            dot.scale.y = 1.35 if idx == 0 else 1.15
            dot.scale.z = 0.55
            dot.color = col
            markers.markers.append(dot)

            # Floating per-car telemetry badge above each car
            tag = Marker()
            tag.header.frame_id = 'map'
            tag.header.stamp = stamp
            tag.ns = 'hud_car'
            tag.id = idx
            tag.type = Marker.TEXT_VIEW_FACING
            tag.action = Marker.ADD
            tag.pose.position.x = float(car['x'])
            tag.pose.position.y = float(car['y'])
            tag.pose.position.z = 2.5 if idx == 0 else 2.0
            tag.scale.z = 1.30 if idx == 0 else 1.05
            if car['collisions'] > 0:
                tag.color = ColorRGBA(r=1.0, g=0.25, b=0.25, a=1.0)
            else:
                tag.color = col
            best_s = f"{car['fastest_lap']:.2f}s" if car['fastest_lap'] is not None else '--.--'
            tag.text = (
                f"{car['name']} L{car['current_lap']}/{self.target_laps} | "
                f"{car['current_lap_time']:.1f}s | BEST {best_s} | {car['speed']:.1f}m/s"
            )
            markers.markers.append(tag)

        # Trackside scoreboard — large, bright, dark-background-friendly text
        board = Marker()
        board.header.frame_id = 'map'
        board.header.stamp = stamp
        board.ns = 'hud_scoreboard'
        board.id = 100
        board.type = Marker.TEXT_VIEW_FACING
        board.action = Marker.ADD
        board.pose.position.x = -8.0
        board.pose.position.y = 30.0
        board.pose.position.z = 5.0
        board.scale.z = 1.6   # was 1.2 — increased 33% for readability
        board.color = ColorRGBA(r=1.0, g=0.98, b=0.60, a=1.0)  # bright yellow; crisp on any bg

        lines = [
            f"★ {self.student_name}  (ID: {self.student_id})",
            f"Track: Sakhir  |  {self.challenge_title}",
            f"Race Time: {snap['race_time']:.1f}s   |   TOTAL COLLISIONS: {snap['total_collisions']}",
        ]
        if self.num_agents == 1:
            c0 = snap['cars'][0]
            b0 = f"{c0['fastest_lap']:.2f}s" if c0['fastest_lap'] is not None else '--.--'
            lines.append(f"LAP: {c0['completed_count']}/{self.target_laps} done (On Lap {c0['current_lap']})")
            lines.append(f"LIVE: {c0['current_lap_time']:.2f}s | BEST: {b0} | {c0['speed']:.2f} m/s")
            for idx, lt in enumerate(c0['lap_times'][-10:]):
                lines.append(f"Lap {idx + 1}: {lt:.2f}s")
        else:
            for c in snap['cars']:
                bc = f"{c['fastest_lap']:.2f}s" if c['fastest_lap'] is not None else '--.--'
                lines.append(
                    f"P{c['rank']} {c['name']}: {c['completed_count']}/{self.target_laps} done "
                    f"(Lap {c['current_lap']}: {c['current_lap_time']:.1f}s | Best {bc} | OT:{c['overtakes']} | Col:{c['collisions']})"
                )
            for evt in snap['overtake_events'][-4:]:
                lines.append(evt)

        board.text = '\n'.join(lines)
        markers.markers.append(board)

        self.hud_marker_pub.publish(markers)
        if self.path_msg.poses:
            self.path_msg.header.stamp = stamp
            self.path_pub.publish(self.path_msg)


def run_with_tk_hud(node: LapTimerHUDNode) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title('F1TENTH Sakhir Telemetry HUD')
    root.configure(bg='#0d1117')
    try:
        root.attributes('-topmost', True)
    except Exception:
        pass

    if node.num_agents == 1:
        _run_single_car_tk(root, node)
    else:
        _run_multi_car_tk(root, node)


def _run_single_car_tk(root, node: LapTimerHUDNode) -> None:
    import tkinter as tk

    root.geometry('500x620+20+20')
    tk.Label(
        root,
        text=f"{node.student_name}",
        font=('DejaVu Sans', 11, 'bold'),
        fg='#58a6ff',
        bg='#0d1117',
    ).pack(pady=(10, 0))
    tk.Label(
        root,
        text=f"ID: {node.student_id}  |  Track: Sakhir",
        font=('DejaVu Sans', 10),
        fg='#79c0ff',
        bg='#0d1117',
    ).pack(pady=(2, 2))
    tk.Label(
        root,
        text=node.challenge_title,
        font=('DejaVu Sans', 10),
        fg='#c9d1d9',
        bg='#0d1117',
    ).pack(pady=(0, 8))

    lap_var = tk.StringVar(value=f'LAP  1 / {node.target_laps}')
    time_var = tk.StringVar(value='00.00 s')
    best_var = tk.StringVar(value='FASTEST: --.-- s')
    status_var = tk.StringVar(value='COLLISIONS: 0   |   SPEED: 0.00 m/s')
    splits_var = tk.StringVar(value='Waiting for Lap 1 completion...')

    tk.Label(root, textvariable=lap_var, font=('DejaVu Sans', 26, 'bold'), fg='#f0f6fc', bg='#161b22', width=18, pady=6).pack(pady=4)
    tk.Label(root, textvariable=time_var, font=('DejaVu Sans Mono', 24, 'bold'), fg='#3fb950', bg='#0d1117').pack(pady=2)
    tk.Label(root, textvariable=best_var, font=('DejaVu Sans Mono', 13, 'bold'), fg='#d29922', bg='#0d1117').pack(pady=2)
    status_lbl = tk.Label(root, textvariable=status_var, font=('DejaVu Sans Mono', 11, 'bold'), fg='#3fb950', bg='#161b22', width=38, pady=5)
    status_lbl.pack(pady=6)
    tk.Label(root, text='COMPLETED LAP TIMES', font=('DejaVu Sans', 10, 'bold'), fg='#8b949e', bg='#0d1117').pack(pady=(8, 2))
    tk.Label(
        root,
        textvariable=splits_var,
        font=('DejaVu Sans Mono', 11),
        fg='#e6edf3',
        bg='#161b22',
        justify='left',
        anchor='nw',
        width=36,
        height=12,
        padx=12,
        pady=8,
    ).pack(pady=4)

    def tick():
        if not rclpy.ok():
            root.destroy()
            return
        for _ in range(15):
            rclpy.spin_once(node, timeout_sec=0.0)
        snap = node.get_snapshot()
        c0 = snap['cars'][0]
        done_n = c0['completed_count']
        lap_var.set(f"DONE: {done_n} / {node.target_laps} LAPS" if done_n >= node.target_laps else f"LAP  {c0['current_lap']} / {node.target_laps}")
        time_var.set(f"{c0['current_lap_time']:05.2f} s")
        if c0['fastest_lap'] is not None:
            best_var.set(f"FASTEST LAP: {c0['fastest_lap']:.2f} s")
        status_var.set(f"COLLISIONS: {c0['collisions']}   |   SPEED: {c0['speed']:.2f} m/s")
        status_lbl.configure(fg='#f85149' if c0['collisions'] > 0 else '#3fb950')
        if c0['lap_times']:
            best_t = min(c0['lap_times'])
            lines = [
                f"Lap {idx + 1:2d}:  {lt:6.2f} s{'  ★ BEST' if abs(lt - best_t) < 1e-6 else ''}"
                for idx, lt in enumerate(c0['lap_times'])
            ]
            splits_var.set('\n'.join(lines))
        root.after(40, tick)

    root.after(40, tick)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass


def _run_multi_car_tk(root, node: LapTimerHUDNode) -> None:
    import tkinter as tk

    root.geometry('920x780+15+15')
    tk.Label(
        root,
        text=f"{node.student_name}  |  ID: {node.student_id}  |  Track: Sakhir",
        font=('DejaVu Sans', 12, 'bold'),
        fg='#58a6ff',
        bg='#0d1117',
    ).pack(pady=(8, 0))
    tk.Label(
        root,
        text=node.challenge_title,
        font=('DejaVu Sans', 10),
        fg='#79c0ff',
        bg='#0d1117',
    ).pack(pady=(2, 4))

    header_var = tk.StringVar(value='RACE TIME: 0.00 s   |   ALL-CAR COLLISIONS: 0')
    header_lbl = tk.Label(
        root,
        textvariable=header_var,
        font=('DejaVu Sans Mono', 11, 'bold'),
        fg='#3fb950',
        bg='#161b22',
        width=78,
        pady=4,
    )
    header_lbl.pack(pady=(0, 8))

    grid = tk.Frame(root, bg='#0d1117')
    grid.pack(fill='both', expand=True, padx=10)
    grid.columnconfigure(0, weight=1)
    grid.columnconfigure(1, weight=1)

    colors = ['#58a6ff', '#ff7b72', '#3fb950', '#d29922']
    card_vars = []
    for idx in range(node.num_agents):
        r, c = divmod(idx, 2)
        frame = tk.Frame(grid, bg='#161b22', highlightbackground=colors[idx % 4], highlightthickness=2, padx=10, pady=6)
        frame.grid(row=r, column=c, sticky='nsew', padx=6, pady=6)

        title_v = tk.StringVar(value=f"{node.display_names[idx]}  [P{idx + 1}]  —  LAP 1 / {node.target_laps} (0 done)")
        stats_v = tk.StringVar(value='Live: 0.00s | Best: --.-- | 0.0 m/s | OT: 0 | Col: 0')
        laps_v = tk.StringVar(value='Completed laps will appear here...')

        tk.Label(frame, textvariable=title_v, font=('DejaVu Sans', 11, 'bold'), fg=colors[idx % 4], bg='#161b22', anchor='w').pack(fill='x')
        tk.Label(frame, textvariable=stats_v, font=('DejaVu Sans Mono', 9, 'bold'), fg='#f0f6fc', bg='#161b22', anchor='w').pack(fill='x', pady=(2, 4))
        tk.Label(frame, textvariable=laps_v, font=('DejaVu Sans Mono', 9), fg='#c9d1d9', bg='#0d1117', justify='left', anchor='nw', width=42, height=6, padx=6, pady=4).pack(fill='both', expand=True)
        card_vars.append((title_v, stats_v, laps_v))

    tk.Label(root, text='LIVE OVERTAKE LOG (WHO OVERTOOK WHOM)', font=('DejaVu Sans', 10, 'bold'), fg='#79c0ff', bg='#0d1117').pack(pady=(6, 2))
    ot_var = tk.StringVar(value='Waiting for first overtake...')
    tk.Label(
        root,
        textvariable=ot_var,
        font=('DejaVu Sans Mono', 10),
        fg='#e6edf3',
        bg='#161b22',
        justify='left',
        anchor='nw',
        width=82,
        height=7,
        padx=10,
        pady=6,
    ).pack(pady=(0, 10), padx=12, fill='x')

    def tick():
        if not rclpy.ok():
            root.destroy()
            return
        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=0.0)
        snap = node.get_snapshot()
        header_var.set(
            f"RACE TIME: {snap['race_time']:6.2f} s   |   ALL-CAR COLLISIONS: {snap['total_collisions']}   |   TOTAL OVERTAKES: {len(snap['overtake_events'])}"
        )
        header_lbl.configure(fg='#f85149' if snap['total_collisions'] > 0 else '#3fb950')

        for idx, car in enumerate(snap['cars']):
            title_v, stats_v, laps_v = card_vars[idx]
            done_n = car['completed_count']
            lap_label = f"DONE {done_n}/{node.target_laps}" if done_n >= node.target_laps else f"LAP {car['current_lap']}/{node.target_laps} ({done_n} done)"
            title_v.set(f"{car['name']}  [P{car['rank']}/{node.num_agents}]  —  {lap_label}")
            best_s = f"{car['fastest_lap']:.2f}s" if car['fastest_lap'] is not None else '--.--'
            stats_v.set(
                f"Live:{car['current_lap_time']:5.1f}s | Best:{best_s} | {car['speed']:4.1f}m/s | OT:{car['overtakes']} | Col:{car['collisions']}"
            )
            if car['lap_times']:
                best_t = min(car['lap_times'])
                items = [
                    f"L{k+1:2d}:{lt:5.1f}s{'*' if abs(lt-best_t)<1e-6 else ' '}"
                    for k, lt in enumerate(car['lap_times'])
                ]
                # Format 2 entries per line so all 10 laps fit cleanly in 5 lines
                rows = ['   '.join(items[p : p + 2]) for p in range(0, len(items), 2)]
                laps_v.set('\n'.join(rows))

        if snap['overtake_events']:
            ot_var.set('\n'.join(snap['overtake_events'][-7:]))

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
