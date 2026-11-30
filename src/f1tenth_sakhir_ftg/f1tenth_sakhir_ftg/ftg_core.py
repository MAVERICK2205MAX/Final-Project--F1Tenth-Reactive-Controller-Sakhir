"""Core Follow-the-Gap + Disparity Extender algorithm for Sakhir F1TENTH."""

from dataclasses import dataclass
import math
import numpy as np


@dataclass
class FTGConfig:
    """Tunable parameters for the reactive Follow-the-Gap controller."""

    # LiDAR preprocessing
    fov_crop_rad: float = math.radians(95.0)
    target_fov_rad: float = math.radians(76.0)
    max_lidar_range: float = 12.0
    smooth_window: int = 3

    # Safety bubble & disparity extender
    disparity_threshold: float = 0.28
    disparity_extend_radius: float = 0.35
    bubble_radius: float = 0.38
    fwd_bubble_radius: float = 0.48
    fwd_bubble_cone_deg: float = 11.5
    fwd_bubble_trigger_dist: float = 5.0
    min_gap_range: float = 1.15
    fallback_gap_range: float = 0.45

    # Gap & target selection
    plateau_ratio: float = 0.90
    gap_center_blend: float = 0.22
    steer_gain: float = 1.25
    max_steer: float = 0.4189
    steer_lpf_alpha: float = 0.72
    max_steer_rate: float = 0.0
    steer_speed_ref: float = 6.2
    steer_speed_pow: float = 1.0
    steer_lpf_speed_slope: float = 0.0

    # Reactive side-wall guard
    side_guard_dist: float = 0.45
    side_guard_gain: float = 0.85

    # Speed scheduling (adaptive steering + obstacle clearance + asymmetric ramp)
    v_max: float = 8.6
    v_min: float = 2.6
    max_speed: float = 8.6
    mid_speed: float = 5.4
    min_speed: float = 2.6
    obstacle_min_speed: float = 2.4
    straight_angle_thresh: float = 5.0
    medium_angle_thresh: float = 15.0
    clear_dist: float = 5.0
    slow_dist: float = 1.5
    obs_cone_deg: float = 20.0
    obs_corridor_half_width: float = 0.88
    accel_rate: float = 18.0
    decel_rate: float = 100.0
    control_dt: float = 0.02
    corner_slow_gain: float = 4.4
    brake_accel_eff: float = 4.8
    stop_margin: float = 0.98
    forward_cone_deg: float = 6.5
    wide_cone_deg: float = 11.5
    pass_speed_slope: float = 0.90
    pass_speed_base: float = 3.8
    corridor_brake_enable: bool = False
    corridor_brake_hw: float = 0.88
    corridor_brake_turn_deg: float = 9.0

    # Optional cooperative following / lane bias (used for steady lead cars)
    lane_bias: float = 0.0
    follow_slow_dist: float = 0.0

    def __post_init__(self) -> None:
        if abs(self.v_max - 8.6) > 1e-6 and abs(self.max_speed - 8.6) < 1e-6:
            self.max_speed = self.v_max
        if abs(self.v_min - 2.6) > 1e-6 and abs(self.min_speed - 2.6) < 1e-6:
            self.min_speed = self.v_min
        if abs(self.max_speed - 8.6) > 1e-6 and abs(self.v_max - 8.6) < 1e-6:
            self.v_max = self.max_speed
        if abs(self.min_speed - 2.6) > 1e-6 and abs(self.v_min - 2.6) < 1e-6:
            self.v_min = self.min_speed


class FollowTheGapCore:
    """Reactive Follow-the-Gap + Disparity Extender + Overtake Splitting controller."""

    def __init__(self, config: FTGConfig | None = None):
        self.cfg = config or FTGConfig()
        self._prev_steer = 0.0
        self._prev_speed = 0.0

    def reset(self) -> None:
        self._prev_steer = 0.0
        self._prev_speed = 0.0

    def compute_control(
        self,
        raw_ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
    ) -> tuple[float, float, dict]:
        """Compute (steer_rad, speed_mps, debug_info) from a LaserScan array."""
        cfg = self.cfg
        n_total = len(raw_ranges)
        angles_full = angle_min + np.arange(n_total, dtype=np.float64) * angle_increment

        # 1. Crop to forward FOV & sanitize
        mask = np.abs(angles_full) <= cfg.fov_crop_rad
        angles = angles_full[mask]
        raw_crop = np.asarray(raw_ranges[mask], dtype=np.float64)
        if cfg.corridor_brake_enable:
            raw_unclipped = np.clip(
                np.nan_to_num(raw_crop, nan=0.0, posinf=30.0, neginf=0.0), 0.0, 30.0
            )
        ranges = np.nan_to_num(
            raw_crop, nan=0.0, posinf=cfg.max_lidar_range, neginf=0.0
        )
        ranges = np.clip(ranges, 0.0, cfg.max_lidar_range)

        if cfg.smooth_window > 1 and len(ranges) >= cfg.smooth_window:
            pad = cfg.smooth_window // 2
            padded = np.pad(ranges, (pad, pad), mode='edge')
            kernel = np.ones(cfg.smooth_window, dtype=np.float64) / cfg.smooth_window
            proc = np.convolve(padded, kernel, mode='valid')
        else:
            proc = ranges.copy()

        front_mask = np.abs(angles) <= math.radians(cfg.forward_cone_deg)
        wide_mask = np.abs(angles) <= math.radians(cfg.wide_cone_deg)
        left_side_mask = (angles >= math.radians(40.0)) & (angles <= math.radians(115.0))
        right_side_mask = (angles <= -math.radians(40.0)) & (angles >= -math.radians(115.0))

        front_dist = float(np.min(proc[front_mask])) if np.any(front_mask) else cfg.max_lidar_range
        wide_dist = float(np.min(proc[wide_mask])) if np.any(wide_mask) else cfg.max_lidar_range
        left_dist = float(np.min(proc[left_side_mask])) if np.any(left_side_mask) else cfg.max_lidar_range
        right_dist = float(np.min(proc[right_side_mask])) if np.any(right_side_mask) else cfg.max_lidar_range

        # 2. Disparity Extender (pads corners, static obstacles, and lead vehicles; scales with speed)
        eff_disp_radius = cfg.disparity_extend_radius + 0.015 * max(0.0, self._prev_speed - 6.5)
        extended = proc.copy()
        diffs = np.abs(np.diff(proc))
        disp_indices = np.where(diffs > cfg.disparity_threshold)[0]
        for idx in disp_indices:
            d_left = proc[idx]
            d_right = proc[idx + 1]
            d_near = min(d_left, d_right)
            if d_near <= 0.05:
                continue
            half_ang = math.asin(min(1.0, eff_disp_radius / d_near))
            n_ext = max(1, int(math.ceil(half_ang / angle_increment)))
            if d_left < d_right:
                end_ext = min(len(extended), idx + 1 + n_ext)
                extended[idx + 1 : end_ext] = np.minimum(extended[idx + 1 : end_ext], d_near)
            else:
                start_ext = max(0, idx + 1 - n_ext)
                extended[start_ext : idx + 1] = np.minimum(extended[start_ext : idx + 1], d_near)

        # Apply gentle lane bias ONLY on wide open straights (never inside corners)
        if abs(cfg.lane_bias) > 1e-4 and front_dist > 4.5:
            bias_weight = 1.0 + cfg.lane_bias * np.sin(angles)
            scored_extended = extended * np.clip(bias_weight, 0.85, 1.15)
        else:
            scored_extended = extended

        # 3. Dual Safety Bubble:
        # (a) Closest overall point (wall/corner protection)
        bubbled = extended.copy()
        closest_idx = int(np.argmin(extended))
        closest_dist = float(extended[closest_idx])
        self._zero_bubble(bubbled, closest_idx, closest_dist, cfg.bubble_radius, angle_increment)

        # (b) Closest forward-corridor obstacle centered on raw scan (not disparity-extended tip)
        # so the bubble cleanly covers the obstacle/car without erasing the adjacent passing lane.
        fwd_cone = np.abs(angles) <= math.radians(cfg.fwd_bubble_cone_deg)
        fwd_indices = np.where(fwd_cone)[0]
        fwd_obs_dist = cfg.max_lidar_range
        if len(fwd_indices) > 0:
            fwd_raw = proc[fwd_indices]
            fwd_obs_dist = float(np.min(fwd_raw))
            if fwd_obs_dist < cfg.fwd_bubble_trigger_dist:
                near_mask = fwd_raw <= (fwd_obs_dist + 0.08)
                near_indices = fwd_indices[near_mask]
                fwd_idx = int(near_indices[len(near_indices) // 2])
                self._zero_bubble(bubbled, fwd_idx, fwd_obs_dist, cfg.fwd_bubble_radius, angle_increment)

        target_mask = np.abs(angles) <= cfg.target_fov_rad
        bubbled_search = np.where(target_mask, bubbled, 0.0)

        dyn_thresh = cfg.min_gap_range
        if fwd_obs_dist < 4.5 and float(np.max(bubbled_search)) > fwd_obs_dist + 1.25:
            dyn_thresh = min(3.8, fwd_obs_dist + 0.70)

        # 4. Select best safe gap and deepest-plateau target
        best_gap = self._select_best_gap(bubbled_search, scored_extended, dyn_thresh)
        if best_gap is None:
            best_gap = self._select_best_gap(bubbled_search, scored_extended, cfg.min_gap_range)
        if best_gap is None:
            best_gap = self._select_best_gap(bubbled_search, scored_extended, cfg.fallback_gap_range)

        if best_gap is not None:
            g_start, g_end = best_gap
            target_idx = self._find_best_point(g_start, g_end, scored_extended)
        else:
            valid_idx = np.where(target_mask)[0]
            target_idx = int(valid_idx[int(np.argmax(proc[valid_idx]))])
            g_start, g_end = target_idx, target_idx + 1

        target_angle = float(angles[target_idx])
        target_dist = float(extended[target_idx])

        # 5. Steering control (speed-adaptive gain prevents high-speed weave) + side-wall guard + LPF
        eff_steer_gain = cfg.steer_gain * min(
            1.0, (cfg.steer_speed_ref / max(cfg.steer_speed_ref, self._prev_speed)) ** cfg.steer_speed_pow
        )
        raw_steer = eff_steer_gain * target_angle
        if left_dist < cfg.side_guard_dist:
            raw_steer -= cfg.side_guard_gain * (cfg.side_guard_dist - left_dist)
        if right_dist < cfg.side_guard_dist:
            raw_steer += cfg.side_guard_gain * (cfg.side_guard_dist - right_dist)
        raw_steer = float(np.clip(raw_steer, -cfg.max_steer, cfg.max_steer))

        eff_lpf = max(
            0.45,
            cfg.steer_lpf_alpha - cfg.steer_lpf_speed_slope * max(0.0, self._prev_speed - 6.0),
        )
        steer = eff_lpf * raw_steer + (1.0 - eff_lpf) * self._prev_steer
        if cfg.max_steer_rate > 0.0:
            max_ds = cfg.max_steer_rate * cfg.control_dt
            steer = float(np.clip(steer, self._prev_steer - max_ds, self._prev_steer + max_ds))
        steer = float(np.clip(steer, -cfg.max_steer, cfg.max_steer))
        self._prev_steer = steer

        # 6. Adaptive velocity scheduling (steering angle + forward obstacle clearance)
        ang_deg = math.degrees(abs(steer))
        if ang_deg <= cfg.straight_angle_thresh:
            v_steer = cfg.max_speed
        elif ang_deg <= cfg.medium_angle_thresh:
            t = (ang_deg - cfg.straight_angle_thresh) / max(
                1e-6, cfg.medium_angle_thresh - cfg.straight_angle_thresh
            )
            v_steer = cfg.max_speed + t * (cfg.mid_speed - cfg.max_speed)
        else:
            max_deg = math.degrees(cfg.max_steer)
            t = min(
                1.0,
                (ang_deg - cfg.medium_angle_thresh)
                / max(1e-6, max_deg - cfg.medium_angle_thresh),
            )
            v_steer = cfg.mid_speed + t * (cfg.min_speed - cfg.mid_speed)

        obs_cone_mask = (np.abs(angles) <= math.radians(cfg.obs_cone_deg)) & (ranges > 0.01)
        corridor_mask = obs_cone_mask & (
            (np.abs(ranges * np.sin(angles)) <= cfg.obs_corridor_half_width)
            | (np.abs(angles) <= math.radians(10.0))
        )
        min_front_dist = (
            float(np.min(ranges[corridor_mask]))
            if np.any(corridor_mask)
            else cfg.max_lidar_range
        )
        if min_front_dist >= cfg.clear_dist:
            v_obs = cfg.max_speed
        elif min_front_dist <= cfg.slow_dist:
            v_obs = cfg.obstacle_min_speed
        else:
            t_obs = (min_front_dist - cfg.slow_dist) / max(
                1e-6, cfg.clear_dist - cfg.slow_dist
            )
            v_obs = cfg.obstacle_min_speed + t_obs * (
                cfg.max_speed - cfg.obstacle_min_speed
            )

        # Safety braking floor ahead of tight walls/hairpins
        if cfg.corridor_brake_enable:
            rel = angles - 0.45 * steer
            corr_m = (
                (np.abs(rel) <= math.radians(16.0))
                & (np.abs(raw_unclipped * np.sin(rel)) <= cfg.corridor_brake_hw)
                & (raw_unclipped > 0.05)
            )
            corr_d = float(np.min(raw_unclipped[corr_m])) if np.any(corr_m) else 30.0
            tight_m = (np.abs(angles) <= math.radians(5.5)) & (raw_unclipped > 0.05)
            tight_d = float(np.min(raw_unclipped[tight_m])) if np.any(tight_m) else 30.0
            clear_dist = min(corr_d, tight_d)
            if ang_deg > cfg.corridor_brake_turn_deg:
                clear_dist = min(clear_dist, front_dist, target_dist)
        else:
            clear_dist = min(front_dist, wide_dist, target_dist)
        v_brake = math.sqrt(
            max(0.0, 2.0 * cfg.brake_accel_eff * max(0.0, clear_dist - cfg.stop_margin))
        )
        target_speed = min(v_steer, v_obs, max(cfg.min_speed, v_brake))

        overtaking_lateral_gap = (
            abs(target_angle) > math.radians(8.0)
            and target_dist > 4.5
            and wide_dist >= 2.15
        )
        if fwd_obs_dist < 3.4 and not overtaking_lateral_gap:
            v_pass = max(cfg.min_speed, cfg.pass_speed_base + cfg.pass_speed_slope * fwd_obs_dist)
            target_speed = min(target_speed, v_pass)

        if front_dist < 1.35 and target_dist < 2.6:
            target_speed = min(target_speed, max(1.6, 1.1 * front_dist))

        follow_d = min(front_dist, fwd_obs_dist) if wide_dist < 2.2 else front_dist
        if cfg.follow_slow_dist > 0.0 and follow_d < cfg.follow_slow_dist:
            ratio = max(0.15, (follow_d - 0.85) / max(0.5, cfg.follow_slow_dist - 0.85))
            target_speed = min(target_speed, max(0.7, cfg.max_speed * ratio))

        # Asymmetric rate limiter (fast decel, smooth accel ramp)
        if target_speed >= self._prev_speed:
            speed = min(target_speed, self._prev_speed + cfg.accel_rate * cfg.control_dt)
        else:
            speed = max(target_speed, self._prev_speed - cfg.decel_rate * cfg.control_dt)
        self._prev_speed = speed

        debug = {
            "target_angle": target_angle,
            "target_dist": target_dist,
            "front_dist": front_dist,
            "min_front_dist": min_front_dist,
            "v_steer": v_steer,
            "v_obs": v_obs,
            "closest_dist": closest_dist,
            "left_dist": left_dist,
            "right_dist": right_dist,
            "gap_width": int(g_end - g_start),
        }
        return steer, float(speed), debug

    @staticmethod
    def _zero_bubble(
        arr: np.ndarray, center_idx: int, dist: float, radius: float, angle_inc: float
    ) -> None:
        if dist > 0.02:
            bubble_ang = math.atan2(radius, dist)
            n_bubble = max(1, int(math.ceil(bubble_ang / angle_inc)))
        else:
            n_bubble = 14
        b_start = max(0, center_idx - n_bubble)
        b_end = min(len(arr), center_idx + n_bubble + 1)
        arr[b_start:b_end] = 0.0

    def _select_best_gap(
        self,
        bubbled: np.ndarray,
        scored: np.ndarray,
        threshold: float,
    ) -> tuple[int, int] | None:
        free = bubbled > threshold
        if not np.any(free):
            return None

        padded = np.concatenate(([False], free, [False]))
        diffs = np.diff(padded.astype(np.int8))
        starts = np.where(diffs == 1)[0]
        ends = np.where(diffs == -1)[0]

        best_score = -1.0
        best_span = None
        for s, e in zip(starts, ends):
            width = e - s
            if width < 6:
                continue
            max_d = float(np.max(scored[s:e]))
            score = float(width) * (max_d ** 0.85)
            if score > best_score:
                best_score = score
                best_span = (int(s), int(e))
        return best_span

    def _find_best_point(
        self,
        start_i: int,
        end_i: int,
        scored: np.ndarray,
    ) -> int:
        seg = scored[start_i:end_i]
        max_val = float(np.max(seg))
        plateau = np.where(seg >= self.cfg.plateau_ratio * max_val)[0]
        if len(plateau) > 0:
            deep_idx = start_i + int(plateau[len(plateau) // 2])
        else:
            deep_idx = start_i + int(np.argmax(seg))

        gap_mid = (start_i + end_i) // 2
        blend = self.cfg.gap_center_blend
        target = int(round((1.0 - blend) * deep_idx + blend * gap_mid))
        return int(np.clip(target, start_i, max(start_i, end_i - 1)))
