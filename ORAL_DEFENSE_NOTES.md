# Oral Defense Study Guide — F1TENTH Reactive Controller Competition

**Student:** ISLAM KAZI MD MAJHARUL  
**Student ID:** 20251588  
**Assigned Track:** Sakhir (`Sakhir_map.png`, `441.2 m` lap length, `~2.26 m` track width)  
**Package:** `f1tenth_sakhir_ftg`

---

## 1. Quick 30-Second Elevator Pitch (How to Open Your Defense)
> "I built a reactive Follow-the-Gap controller enhanced with a LiDAR Disparity Extender, dual safety bubbles, side-wall clearance guard, and dynamic speed scheduling in ROS 2 Humble. On the Sakhir circuit (`~2.26 m` wide with tight 180° hairpins), my controller navigates all 5 static obstacles and overtakes 3 slower lead robots from the rear of a 5 m-spaced formation across 10 consecutive laps with 0 collisions, while an automated odometry-based lap timer and HUD record every split and rosbag topic."

---

## 2. Core Algorithm Q&A (Follow-the-Gap)

### Q1: What are the exact steps your `FollowTheGapCore.compute_control()` runs on each `/scan` callback?
1. **FOV Cropping & Sanitization:** Crops the 1080-beam, 4.7 rad (`270°`) `LaserScan` to `±95°` (`fov_crop_rad`), replaces `NaN`/`Inf` with `0.0` / `max_lidar_range` (`12.0 m`), clips to `[0, 12.0]`, and applies a 3-beam moving average (`smooth_window = 3`) to suppress LiDAR noise without blurring obstacle edges.
2. **Disparity Extender:** Scans adjacent beams (`|r[i+1] - r[i]| > 0.28 m`). Wherever depth jumps suddenly (a corner apex, static obstacle edge, or opponent car edge), it extends the closer distance `d_near` across `ceil(asin(0.35 / d_near) / angle_inc)` beams so the car treats the edge as padded by half the vehicle width (`0.155 m`) plus safety margin (`0.195 m`).
3. **Dual Safety Bubble:**
   - **Global wall bubble:** Finds the closest overall point (`argmin(extended)`) and zeros out a physical radius `bubble_radius = 0.38 m` around it (`n = ceil(atan2(r, d) / angle_inc)`).
   - **Forward-corridor bubble:** Finds the closest raw obstacle hit inside the narrow forward cone (`±11.5°`, triggered below `5.0 m`), centers on the median beam of that raw obstacle (never on the disparity-extended tip!), and zeros `fwd_bubble_radius = 0.48 m` around it. Why? On a narrow `2.26 m` track, the side walls at `±90°` are only `1.13 m` away — closer than a car `3 m` ahead! Centering on the raw scan splits the corridor cleanly into left/right passing lanes without erasing the open passing gap.
4. **Best Safe Gap Selection (`_select_best_gap`):** Thresholds beams into contiguous free-space runs (`bubbled > dyn_thresh`, ignoring gaps narrower than 6 beams). Each valid gap is scored by `width * (max_depth ** 0.85)` so the car favors gaps that are both wide and deep, rather than tiny narrow cracks.
5. **Target Point Selection (`_find_best_point`):** Instead of steering directly at the raw maximum beam (which hugs the outer wall on corners), it finds all beams within `90%` (`plateau_ratio = 0.90`) of the gap's maximum depth, picks the midpoint of that deep plateau, and blends it with the geometric gap center (`gap_center_blend = 0.22`).
6. **Steering & Side-Wall Guard:** Computes `steer = 1.25 * target_angle`, applies a gentle repulsive correction (`side_guard_gain = 0.85`) if left or right clearance (`40°..115°`) drops below `0.45 m` (`side_guard_dist`, which also keeps ego from cutting across an opponent's nose mid-overtake), smooths with a low-pass filter (`alpha = 0.72`), and clamps to `±0.4189 rad` (`±24°`).

### Q2: Why did you add the Disparity Extender instead of using basic Follow-the-Gap alone?
Basic Follow-the-Gap only draws a bubble around the **single closest point**. On a real F1TENTH track, a corner wall or an obstacle edge creates a sudden depth jump where the car's body (`0.31 m` wide) would clip the corner even though the center LiDAR beam clears it. Extending every disparity by `0.35 m` makes the car "see" corners and obstacles at its true physical half-width plus safety margin.

### Q3: How does your Dynamic Speed Controller work?
Speed is computed as the **minimum** of physics-informed limits, floored at `v_min = 2.6 m/s` (unless yielding closely behind a car):
1. **Top speed cap:** `v_max = 8.6 m/s` on open straights.
2. **Cornering grip limit:** `v_corner = v_max / (1 + 4.4 * |steer| ** 1.25)` — smoothly slows down as steering angle grows.
3. **Kinematic braking limit:** `v_brake = sqrt(2 * 4.8 * max(0, clear_dist - 0.98))`. When `wide_dist < 2.05 m` or `target_dist < 6.0 m` (approaching a corner), `clear_dist = min(front_dist, wide_dist, target_dist)`; only when a passing lane opens deep ahead (`>= 6.0 m`) does it keep higher passing pace.
4. **Obstacle & close-bumper moderation:** When an obstacle or car is within `3.4 m` in the forward corridor, speed is capped by `3.8 + 0.90 * fwd_obs_dist`; if dead-ahead `front_dist < 1.35 m` and `target_dist < 2.6 m`, it brakes smoothly (`1.1 * front_dist`, floored at `1.6 m/s`) instead of forcing a blind pass.

Wait-free braking vs smooth acceleration: if `target_speed < prev_speed`, the car brakes immediately; otherwise it ramps up by at most `+0.40 m/s` per step to avoid wheel slip.

---

## 3. Challenge 1 & Challenge 2 Architecture Q&A

### Q4: How did you set up the 5 static obstacles on Sakhir (Challenge 1)?
- Using `Sakhir_map.yaml` (`resolution = 0.05695 m/px`), I extracted the 441.2 m track centerline (`sakhir_centerline.csv`) and painted 5 `0.456 m × 0.456 m` obstacles into `Sakhir_obs_map.png` at 5 straight/gentle sections (`s = 24 m, 96 m, 202 m, 252 m, 365 m`), alternating `±0.40 m` laterally from the centerline so a `~1.3 m` passing lane always remains open.
- `sakhir_visualizer_node.py` also renders those 5 obstacles as 3D red cubes (`OBS 1..OBS 5`) and draws the Sakhir walls and Start/Finish line in RViz2.

### Q5: How did you support 4 robots simultaneously when `F1Tenth-Repository` only supports 2?
- The base `gym_bridge.py` in `widegonz/F1Tenth-Repository` explicitly restricts `num_agent` to `1` or `2`. However, the underlying physics simulator (`f1tenth_gym`, `f110_gym:f110-v0`) natively supports arbitrary `N` agents, including inter-vehicle LiDAR ray-casting (`ray_cast_agents`) and GJK body collision checking (`collision_multiple`).
- I wrote `multi_agent_gym_bridge.py`, which initializes `f110-v0` with `num_agents = 4` (`ego_racecar`, `opp_1`, `opp_2`, `opp_3`), spawns the 3 lead robots 5.0 m apart ahead of `ego_racecar` (`0 m, +5 m, +10 m, +15 m` along the main straight at `theta = 1.5263 rad`), publishes each robot's `/scan`, `/odom`, and TF tree, and publishes true physics collisions on `/sim/collisions`.

### Q6: How do the 3 opponent robots drive, and how does Ego overtake them?
- All 4 robots run the **exact same `ftg_controller` node** (Follow-the-Gap from Part 1), configured via ROS 2 parameters in `config/challenge2_dynamic.yaml`.
- `opp_1`, `opp_2`, and `opp_3` cruise at a brisk steady pace (`v_max = 4.6 m/s`, `v_min = 2.3 m/s`, `follow_slow_dist = 3.5 m`) with a slight right-lane bias (`lane_bias = -0.12`, applied only on wide open straights where `front_dist > 4.5 m`), maintaining tight pack pacing (`~105–106 s` per lap).
- `ego_racecar` runs at full race pace (`v_max = 8.6 m/s`, `lane_bias = 0.0`). Because `f110_gym` ray-casts the opponents directly into ego's `/scan`, ego treats each slower robot as a dynamic obstacle: the raw-centered forward-corridor bubble + adaptive gap threshold (`dyn_thresh`) splits the open track beside the lead robot into a clear passing gap, allowing ego to overtake cleanly.

---

## 4. Lap Counter, Timer & Rosbag Q&A

### Q7: How does `lap_timer_hud_node.py` count laps without false triggers?
- It transforms ego's odometry `(x, y)` into the Start/Finish frame at `(sx = -0.026, sy = 0.0, stheta = 1.5263)`:
  - Longitudinal signed distance: `s_proj = dx * cos(stheta) + dy * sin(stheta)`
  - Lateral offset: `lat = |-dx * sin(stheta) + dy * cos(stheta)|`
- **Three-part debounce guard:**
  1. `left_start` becomes `True` only after driving `> 10.0 m` (`leave_start_dist`) away from start.
  2. A crossing triggers only on a forward sign transition `prev_proj < 0 <= s_proj` with `lat < 2.2 m`.
  3. Elapsed time since the previous crossing must exceed `min_lap_time = 20.0 s`.
- Lap splits use simulated race time from `/sim/time` so CPU fluctuations never distort lap times.

### Q8: How do you record, inspect, and replay ROS 2 bags?
- **Record all topics:** `ros2 bag record -a -o rosbags/f1tenth_run_01` (wrapped in `./record_bag_static.sh` and `./record_bag_dynamic.sh`).
- **Verify:** `ros2 bag info rosbags/f1tenth_run_01` (shows duration, message count, topics like `/scan`, `/drive`, `/ego_racecar/odom`, `/tf`, storage format).
- **Replay:** `ros2 bag play rosbags/f1tenth_run_01` (or `--rate 0.5` for slow-motion inspection).

---

## 5. Likely Professor Follow-Up Questions & Quick Answers
- **"What happens if a parameter like `bubble_radius` is too small or too large?"**  
  Too small (`< 0.20 m`) -> the car's outer corner clips obstacles/walls. Too large (`> 0.70 m`) -> on a `2.26 m` track, the bubble swallows the entire drivable lane and leaves no valid passing gap. `0.38 m` (wall) / `0.48 m` (forward obstacle) balances safety and passing room.
- **"Why did you use `±95°` / `±76°` instead of the full `270°` scan?"**  
  Beams behind `±90°` point toward walls behind the rear axle; including them in gap selection could cause the car to steer backward in tight corners. Cropping to the forward hemisphere keeps gap selection strictly forward-progressing.
- **"How do you guarantee 0 collisions in Challenge 2 when Ego approaches a tight corner behind a car?"**  
  In `ftg_core.py`, whenever `target_dist < 6.0 m` or `wide_dist < 2.05 m` (entering a corner behind traffic rather than on an open passing straight), `clear_dist` falls back strictly to `min(front_dist, wide_dist, target_dist)`, braking ego cleanly behind the lead car through the apex and executing the overtake on the exit straight.
