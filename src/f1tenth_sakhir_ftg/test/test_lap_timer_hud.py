import csv
import json
import os
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Int32MultiArray, String

from f1tenth_sakhir_ftg.lap_timer_hud_node import LapTimerHUDNode

_CENTERLINE_CSV = os.path.join(
    os.path.dirname(os.path.dirname(__file__)), 'maps', 'sakhir_centerline.csv'
)


def _make_odom(x: float, y: float, vx: float = 5.5) -> Odometry:
    msg = Odometry()
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.twist.twist.linear.x = float(vx)
    return msg


def test_lap_timer_counts_10_laps_and_overtakes():
    rclpy.init()
    try:
        node = LapTimerHUDNode()
        node.enable_gui_hud = False
        pts = []
        with open(_CENTERLINE_CSV) as f:
            for row in csv.DictReader(f):
                pts.append((float(row['x']), float(row['y'])))

        sim_t = 0.0
        dt_step = 80.0 / len(pts)
        # Verify start-line jitter does NOT trigger false lap count before leaving start
        for jitter_y in [-0.1, 0.05, -0.05, 0.1]:
            t_msg = Float64()
            t_msg.data = sim_t
            node._sim_time_cb(t_msg)
            node._odom_cb(0, _make_odom(-0.026, jitter_y))
            sim_t += 0.1
        assert node.get_snapshot()['completed_count'] == 0

        for _ in range(10):
            for x, y in pts:
                t_msg = Float64()
                t_msg.data = sim_t
                node._sim_time_cb(t_msg)
                node._odom_cb(0, _make_odom(x, y, vx=6.0))
                sim_t += dt_step
            t_msg = Float64()
            t_msg.data = sim_t
            node._sim_time_cb(t_msg)
            node._odom_cb(0, _make_odom(-0.026, 0.2, vx=6.0))
            sim_t += 0.1

        c_msg = Int32MultiArray()
        c_msg.data = [0]
        node._collisions_cb(c_msg)

        snap = node.get_snapshot()
        assert snap['completed_count'] == 10
        assert snap['ego_collisions'] == 0
        assert snap['fastest_lap'] is not None
        assert all(75.0 <= lt <= 85.0 for lt in snap['lap_times'])
        node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_multicar_hud_tracks_all_4_cars_and_pairwise_overtakes():
    rclpy.init()
    try:
        node = LapTimerHUDNode(
            parameter_overrides=[
                Parameter('enable_gui_hud', value=False),
                Parameter('num_agent', value=4),
                Parameter('agent_namespaces', value=['ego_racecar', 'opp_1', 'opp_2', 'opp_3']),
                Parameter(
                    'centerline_csv',
                    value=_CENTERLINE_CSV,
                ),
            ]
        )

        pts = []
        with open(_CENTERLINE_CSV) as f:
            for row in csv.DictReader(f):
                pts.append((float(row['x']), float(row['y'])))
        n_pts = len(pts)

        # Simulate 2 laps with ego fastest and opp_1 faster than opp_2, opp_3
        sim_t = 0.0
        idx_float = [0.0, 10.0, 20.0, 30.0]
        rates = [1.0, 0.72, 0.62, 0.54]
        for _ in range(int(n_pts * 2.2)):
            t_msg = Float64()
            t_msg.data = sim_t
            node._sim_time_cb(t_msg)
            for i in range(4):
                p = pts[int(idx_float[i]) % n_pts]
                node._odom_cb(i, _make_odom(p[0], p[1], vx=5.0 + (3 - i)))
                idx_float[i] += rates[i]
            sim_t += 0.1

        snap = node.get_snapshot()
        assert len(snap['cars']) == 4
        assert snap['cars'][0]['completed_count'] == 2
        assert snap['cars'][1]['completed_count'] >= 1
        assert snap['cars'][2]['completed_count'] >= 1
        assert snap['cars'][3]['completed_count'] >= 1
        assert snap['cars'][0]['overtakes'] >= 3
        assert snap['cars'][1]['overtakes'] >= 1
        assert any('EGO overtook OPP 1' in e for e in snap['overtake_events'])
        assert any('OPP 1 overtook OPP 2' in e for e in snap['overtake_events'])
        node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_phase_transition_resets_hud_state():
    rclpy.init()
    try:
        node = LapTimerHUDNode()
        node.enable_gui_hud = False
        assert node.get_snapshot()['num_agents'] == 1

        trans_msg = String()
        trans_msg.data = json.dumps({
            'phase': 'transition',
            'banner': 'PHASE 1 COMPLETE -> STARTING PHASE 2: 4-ROBOT OVERTAKING',
        })
        node._phase_cb(trans_msg)
        assert 'STARTING PHASE 2' in node.get_snapshot()['banner']

        p2_msg = String()
        p2_msg.data = json.dumps({
            'phase': 2,
            'title': 'Phase 2: Dynamic Obstacles (4 Robots)',
            'agent_namespaces': ['ego_racecar', 'opp1', 'opp2', 'opp3'],
            'target_laps': 10,
            'banner': '',
        })
        node._phase_cb(p2_msg)
        snap = node.get_snapshot()
        assert snap['phase'] == 2
        assert snap['num_agents'] == 4
        assert snap['banner'] == ''
        assert len(snap['cars']) == 4
        assert snap['completed_count'] == 0
        node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
