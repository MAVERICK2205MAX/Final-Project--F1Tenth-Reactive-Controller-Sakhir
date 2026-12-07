# F1TENTH Reactive Controller Competition — Sakhir Track (ROS 2 Humble)

> **FINAL COMPETITION VIDEO SUBMISSION:**  
> [![Watch on YouTube — F1TENTH Sakhir 4-Robot Overtaking & 10-Lap Demo](https://img.youtube.com/vi/lHycmqwFtIg/hqdefault.jpg)](https://youtu.be/lHycmqwFtIg)  
> **[Watch on YouTube — F1TENTH Sakhir 4-Robot Overtaking & 10-Lap Demo](https://youtu.be/lHycmqwFtIg)**  
> *Includes: Sakhir track, 5 static obstacles, 4-robot 5.00m overtaking formation, lap counter (`1/10 -> 10/10`), lap-by-lap timer, `0` collisions, and ROS 2 bag recording/info/replay.*
>
> **CLOSE-UP VIDEO (4-ROBOT OVERTAKING & 5 STATIC OBSTACLES):**  
> [![Watch on YouTube — F1TENTH Sakhir Close-Up](https://img.youtube.com/vi/mUpGF6Lz7hA/hqdefault.jpg)](https://youtu.be/mUpGF6Lz7hA)  
> **[Watch on YouTube — F1TENTH Sakhir Close-Up (4-Robot Overtaking & 5 Static Obstacles)](https://youtu.be/mUpGF6Lz7hA)**

---

## Student & Project Information
- **Course:** Autonomous Vehicles (II PAO 2026)
- **Student:** ISLAM KAZI MD MAJHARUL ( | Student ID: `20251588` | GitHub: [`MAVERICK2205MAX`](https://github.com/MAVERICK2205MAX))
- **Group:** Group 2
- **Assigned Circuit:** **Sakhir International Circuit** (`Sakhir_map.png` / `Sakhir_obs_map.png`, `441.2 m` lap length, `~2.26 m` width)
- **ROS 2 Distribution:** ROS 2 Humble Hawksbill (Ubuntu 22.04 LTS)
- **Simulator Base:** [`widegonz/F1Tenth-Repository`](https://github.com/widegonz/F1Tenth-Repository) + [`f1tenth/f1tenth_gym`](https://github.com/f1tenth/f1tenth_gym)
- **Package Name:** `f1tenth_sakhir_ftg`

---

## Table of Contents
1. [Algorithm Overview (Reactive Follow-the-Gap)](#1-algorithm-overview-reactive-follow-the-gap)
2. [Verified 10-Lap Competition Results](#2-verified-10-lap-competition-results)
3. [Repository & Code Structure](#3-repository--code-structure)
4. [Installation & Build Instructions](#4-installation--build-instructions)
5. [Execution Instructions (Challenges 1 & 2)](#5-execution-instructions-challenges-1--2)
6. [ROS 2 Bag Recording, Verification & Playback](#6-ros-2-bag-recording-verification--playback)
7. [Oral Defense Preparation](#7-oral-defense-preparation)

---

## 1. Algorithm Overview (Reactive Follow-the-Gap)

The reactive controller in [`ftg_core.py`](src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/ftg_core.py) and [`ftg_controller_node.py`](src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/ftg_controller_node.py) implements an enhanced **Follow-the-Gap + Disparity Extender** pipeline tuned for Sakhir's narrow `2.26 m` corridors, `180°` hairpins, static obstacles, and multi-robot overtaking:

1. **LiDAR Preprocessing (`/scan`):**
   - Crops the 1080-beam (`4.7 rad`) `LaserScan` to the forward `±95°` (`fov_crop_deg = 95.0`) so rear walls never pull gap selection backward.
   - Replaces `NaN` with `0.0` and `+inf` with `12.0 m` (`max_lidar_range`), clips to `[0.0, 12.0]`, and applies a 3-beam moving average (`smooth_window = 3`).
2. **Disparity Extender:**
   - Scans adjacent LiDAR beams for sudden depth jumps (`|r[i+1] - r[i]| > 0.28 m`).
   - Extends the closer obstacle/corner distance `d_near` laterally by `asin(0.35 / d_near)` radians (`disparity_extend_radius = 0.35 m`), accounting for half the `0.31 m` car width plus safety margin.
3. **Dual Safety Bubble:**
   - **Global Wall Bubble:** Zeros a `0.38 m` physical radius around the closest LiDAR return to protect against walls and tight hairpin apexes.
   - **Forward-Corridor Bubble:** Finds the closest raw obstacle inside `±11.5°` (triggered below `5.0 m`), centered on the obstacle's raw beam median (not its disparity-extended edge), and zeros a `0.48 m` radius around it. On a narrow `2.26 m` track, the side walls (`1.13 m` away) are closer than a lead robot `3 m` ahead, so this second bubble splits the corridor cleanly into left/right passing lanes.
4. **Gap Selection & Deep-Plateau Target Point:**
   - Applies an adaptive gap threshold when a closer obstacle (`< 4.5 m`) blocks the straight while deeper passing lanes exist (`> fwd_obs_dist + 1.25 m`).
   - Scores contiguous free-space runs (`width >= 6` beams) by `width * (max_depth ** 0.85)`.
   - Selects the midpoint of the `90%` max-depth plateau inside the winning gap blended with the gap center (`gap_center_blend = 0.22`), preventing wall-hugging.
5. **Steering & Side-Wall Guard:**
   - Proportional steering (`steer_gain = 1.25`) + repulsive lateral guard across `40°..115°` when side clearance falls below `0.45 m` (`side_guard_gain = 0.85`), low-pass filtered (`alpha = 0.72`) and clamped to `±0.4189 rad`.
6. **Dynamic Speed Scheduling:**
   - Accelerates up to `8.6 m/s` on open straights.
   - Slows smoothly in turns via `v_corner = v_max / (1 + 4.4 * |steer| ** 1.25)` and brakes ahead of tight corners/obstacles via `v_brake = sqrt(2 * 4.8 * max(0, clear_dist - 0.98))`, with a floor of `v_min = 2.6 m/s`.

### Multi-Robot Overtaking Architecture (Challenge 2)
Because the stock `f1tenth_gym_ros/gym_bridge.py` enforces `1 <= num_agent <= 2`, [`multi_agent_gym_bridge.py`](src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/multi_agent_gym_bridge.py) wraps `f110_gym:f110-v0` directly with `num_agents = 4`, spawning:
- `ego_racecar` at `(x = -0.026, y = 0.000, theta = 1.5263)` (rear of formation)
- `opp_1` at `(x = 0.202, y = 5.000, theta = 1.5263)` (`+5.0 m` ahead)
- `opp_2` at `(x = 0.430, y = 10.000, theta = 1.5263)` (`+10.0 m` ahead)
- `opp_3` at `(x = 0.657, y = 15.000, theta = 1.5263)` (`+15.0 m` ahead)

All 4 vehicles run the same `ftg_controller` node: `opp_1..opp_3` cruise at a brisk steady pace (`v_max = 4.6 m/s`, `v_min = 2.3 m/s`, `follow_slow_dist = 3.5 m`) so all 4 cars stay tightly grouped, while `ego_racecar` (`v_max = 8.6 m/s`) perceives them via LiDAR ray-casting and overtakes cleanly.

### Automated Lap Counter & Telemetry HUD
[`lap_timer_hud_node.py`](src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/lap_timer_hud_node.py) subscribes to `/ego_racecar/odom`, `/sim/time`, `/sim/collisions`, and opponent odometry, detecting start/finish crossings with hysteresis (`leave_start_dist = 10.0 m`, `lat < 2.2 m`, `min_lap_time = 20.0 s`) and displaying live telemetry in:
- A dedicated **Desktop Telemetry HUD window** (`tkinter`)
- **RViz2 3D HUD Markers** (`/hud_markers`) and ego trajectory (`/ego_path`)
- Live ROS 2 terminal split logs

---

## 2. Verified 10-Lap Competition Results

Verified across 10 full consecutive laps (`441.2 m` per lap) at `50 Hz` control / `100 Hz` RK4 physics in `f110_gym:f110-v0`:

### Challenge 1 — 5 Static Obstacles (Sakhir)
| Lap | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | **Fastest** | **Avg Velocity** | **Collisions** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Time (s)** | `88.85` | `85.27` | `86.39` | `87.40` | `87.35` | `87.39` | `87.65` | `88.17` | **`84.86`** | `88.53` | **`84.86 s`** | **`5.06 m/s`** | **`0`** |

### Challenge 2 — 4-Robot Dynamic Overtaking (All 4 Vehicles Complete 10 Laps)
| Vehicle | Role | Laps Completed | Fastest Lap | 10-Lap Total Time | Avg Velocity | Collisions |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `ego_racecar` | Overtaking Ego (`v_max = 8.6 m/s`) | `10 / 10` | **`85.62 s`** | `883.4 s` | **`4.99 m/s`** | **`0`** |
| `opp_1` | Lead Robot 1 (`+5 m`, `v_max = 4.6 m/s`) | `10 / 10` | `106.09 s` | `1073.4 s` | `4.11 m/s` | **`0`** |
| `opp_2` | Lead Robot 2 (`+10 m`, `v_max = 4.6 m/s`) | `10 / 10` | `106.24 s` | `1070.4 s` | `4.12 m/s` | **`0`** |
| `opp_3` | Lead Robot 3 (`+15 m`, `v_max = 4.6 m/s`) | `10 / 10` | `105.01 s` | `1067.8 s` | `4.13 m/s` | **`0`** |

---

## 3. Repository & Code Structure

```text
f1tenth_final/
├── README.md                              # Complete tutorial, results, & run guide
├── ORAL_DEFENSE_NOTES.md                  # Oral defense Q&A study guide
├── .gitignore                             # Excludes build/, install/, log/, rosbags/
├── install_system_deps.sh                 # ROS 2 Humble & system dependency installer
├── run_challenge1_static.sh               # One-command launcher: Challenge 1 (5 obstacles)
├── run_challenge2_dynamic.sh              # One-command launcher: Challenge 2 (4 robots)
├── record_bag_static.sh                   # Records all topics -> rosbags/f1tenth_run_01
├── record_bag_dynamic.sh                  # Records all topics -> rosbags/f1tenth_run_02
├── verify_bag.sh                          # Runs ros2 bag info & prints replay commands
└── src/
    └── f1tenth_sakhir_ftg/
        ├── package.xml
        ├── setup.py / setup.cfg
        ├── config/
        │   ├── challenge1_static.yaml     # 1-agent Sakhir 5-obstacle & ego FTG parameters
        │   └── challenge2_dynamic.yaml    # 4-agent formation & controller parameters
        ├── f1tenth_sakhir_ftg/
        │   ├── ftg_core.py                # Shared Follow-the-Gap + Disparity Extender core
        │   ├── ftg_controller_node.py     # ROS 2 LaserScan -> AckermannDriveStamped node
        │   ├── multi_agent_gym_bridge.py  # 1-to-N agent f110_gym ROS 2 bridge + collisions
        │   ├── lap_timer_hud_node.py      # Lap counter, timer, RViz markers & Tk HUD
        │   └── sakhir_visualizer_node.py  # 3D Sakhir walls, start/finish & obstacle markers
        ├── launch/
        │   ├── challenge1_static_launch.py
        │   └── challenge2_dynamic_launch.py
        ├── maps/
        │   ├── Sakhir_map.png / .yaml     # Official Sakhir circuit map
        │   ├── Sakhir_obs_map.png / .yaml # Sakhir with 5 static obstacles
        │   ├── sakhir_obstacles.yaml      # Exact obstacle coordinates
        │   └── sakhir_centerline.csv      # 441.2m centerline waypoints
        ├── rviz/
        │   └── sakhir.rviz                # RViz2 layout for 4 cars, HUD, & track markers
        ├── urdf/
        │   └── racecar.xacro              # Color-parameterized racecar URDF
        └── test/
            ├── test_ftg_core.py       # Unit tests for FTG controller logic
            └── test_lap_timer_hud.py  # 10-lap counter, jitter debounce & timer tests
```

---

## 4. Installation & Build Instructions

```bash
# 1. Install system & ROS 2 Humble dependencies (if on a fresh Ubuntu 22.04 machine)
sudo bash install_system_deps.sh

# 2. Install f1tenth_gym Python backend (preserving ROS 2 numpy compatibility)
git clone https://github.com/f1tenth/f1tenth_gym.git
pip3 install --user "gym==0.19.0" "numba==0.56.4" "pyglet<1.5" pyopengl transforms3d
pip3 install --user --no-deps -e ./f1tenth_gym

# 3. Build the ROS 2 package
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --packages-select f1tenth_sakhir_ftg
source install/setup.bash

# 4. Run unit tests
PYTHONPATH="src/f1tenth_sakhir_ftg:${PYTHONPATH:-}" python3 -m pytest -v src/f1tenth_sakhir_ftg/test/
```

---

## 5. Execution Instructions (Challenges 1 & 2)

### Challenge 1 — Static Obstacle Challenge (5 Obstacles on Sakhir)
```bash
cd ~/f1tenth_final
./run_challenge1_static.sh
```
This launches the simulator with `Sakhir_obs_map`, all 5 static obstacles, the Follow-the-Gap ego controller, RViz2 visualization, and the live **F1TENTH Sakhir Telemetry HUD** window.

### Challenge 2 — Dynamic Obstacle Challenge (4 Robots, 5 m Spacing)
```bash
cd ~/f1tenth_final
./run_challenge2_dynamic.sh
```
This spawns `opp_3` (`+15 m`), `opp_2` (`+10 m`), `opp_1` (`+5 m`), and `ego_racecar` (`0 m`, rear of formation), runs Follow-the-Gap on all 4 robots, and tracks overtakes + 10-lap split times with 0 collisions.

---

## Vehicle Controller Architecture (4-Car Multi-Agent Setup)
- **Shared Vehicle Controller (1 Codebase, 4 Running Instances):** All 4 cars run the same reactive Follow-the-Gap + Disparity Extender controller (`ftg_core.py` + `ftg_controller_node.py`), launched as **4 independent ROS 2 nodes** (`ftg_controller_ego`, `ftg_controller_opp1`, `ftg_controller_opp2`, `ftg_controller_opp3`) with per-car parameters from `ftg_params.yaml` and `challenge2_dynamic.yaml`.
- **Supporting ROS 2 Nodes:** `multi_agent_gym_bridge.py` (4-agent `f1tenth_gym` physics & LiDAR/odom bridge), `lap_timer_hud_node.py` (lap timer, overtake/collision tracker & HUD), `sakhir_visualizer_node.py` (track & obstacle markers), and `competition_manager.py`.
- **Total Python Modules (`src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/`):** **6 Python files** total:
  1. `ftg_core.py` — Core Follow-the-Gap + Disparity Extender + adaptive velocity algorithm (`FollowTheGapCore`).
  2. `ftg_controller_node.py` — ROS 2 controller node (`ftg_controller`), launched **4 times** in parallel (`ftg_controller_ego`, `ftg_controller_opp1`, `ftg_controller_opp2`, `ftg_controller_opp3`) with per-car parameters from `ftg_params.yaml` and `challenge2_dynamic.yaml`.
  3. `multi_agent_gym_bridge.py` — 4-agent `f1tenth_gym` physics & LiDAR/odometry bridge (`multi_agent_gym_bridge`).
  4. `lap_timer_hud_node.py` — Lap timer, overtake/collision tracker, and Telemetry HUD (`lap_timer_hud`).
  5. `sakhir_visualizer_node.py` — Track, centerline, obstacle, and start/finish RViz2 marker publisher (`sakhir_visualizer`).
  6. `competition_manager.py` — Competition phase manager (`competition_manager`).
- **Controller & Config File Locations (Main Car + Other 3 Cars):**
  - **Shared Control Algorithm:** `src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/ftg_core.py` and `src/f1tenth_sakhir_ftg/f1tenth_sakhir_ftg/ftg_controller_node.py`
  - **Main Car (`EGO`) Parameters:** `src/f1tenth_sakhir_ftg/config/ftg_params.yaml` (`ftg_controller_ego`)
  - **Other 3 Cars (`opp1`, `opp2`, `opp3`) + 4-Car Grid:** `src/f1tenth_sakhir_ftg/config/challenge2_dynamic.yaml` (`ftg_controller_opp1`, `ftg_controller_opp2`, `ftg_controller_opp3`)
  - **Master Launch File:** `src/f1tenth_sakhir_ftg/launch/full_competition.launch.py`

---

## 6. 📦 ROS 2 Bag Benchmark Datasets — Final Project (F1Tenth)

**Course:** Autonomous Vehicles (II PAO 2026)  
**Student:** ISLAM KAZI MD MAJHARUL ( | GitHub: [`MAVERICK2205MAX`](https://github.com/MAVERICK2205MAX))  
**Group:** Group 2 | **Assigned Circuit:** Sakhir International Circuit

All ROS 2 bag recordings are saved inside `/home/admin1/f1tenth_final/rosbags/` (git-ignored via `.gitignore`).

### Option A — Helper Scripts (`src/f1tenth_sakhir_ftg/scripts/`)
While Challenge 1 or Challenge 2 is running, open a second terminal:

```bash
# Record Challenge 1 (all topics -> rosbags/f1tenth_run_01)
./src/f1tenth_sakhir_ftg/scripts/record_bag.sh f1tenth_run_01

# OR Record Challenge 2 (all topics -> rosbags/f1tenth_run_02)
./src/f1tenth_sakhir_ftg/scripts/record_bag.sh f1tenth_run_02
```
Press **`Ctrl + C`** in the recording terminal once finished to stop and save the recording.

### Option B — Direct `ros2 bag` Commands
```bash
cd /home/admin1/f1tenth_final/rosbags

# Record all active ROS 2 topics
ros2 bag record -a -o f1tenth_run_01
# Press Ctrl + C to stop and save recording

# Inspect recorded bag (duration, message counts, topics, storage format)
ros2 bag info f1tenth_run_01

# Replay at normal speed (1.0x)
ros2 bag play f1tenth_run_01

# Replay at half speed (0.5x)
ros2 bag play f1tenth_run_01 --rate 0.5
```

### Option C — Auto-Record from Launch File
```bash
# Challenge 1 with auto-recording
ros2 launch f1tenth_sakhir_ftg challenge1_static_launch.py record_bag:=true bag_name:=f1tenth_run_01

# Challenge 2 with auto-recording
ros2 launch f1tenth_sakhir_ftg challenge2_dynamic_launch.py record_bag:=true bag_name:=f1tenth_run_02
```

### Verify & Replay Scripts
```bash
# Verify key topics (/scan, /odom, /drive, /tf) have > 0 messages
./src/f1tenth_sakhir_ftg/scripts/verify_bag.sh f1tenth_run_01

# Replay at normal speed or half speed (--half)
./src/f1tenth_sakhir_ftg/scripts/play_bag.sh f1tenth_run_01
./src/f1tenth_sakhir_ftg/scripts/play_bag.sh f1tenth_run_01 --half
```

---

## 7. Oral Defense Preparation
See [`ORAL_DEFENSE_NOTES.md`](ORAL_DEFENSE_NOTES.md) for a concise Q&A guide covering the Disparity Extender, Dual Safety Bubble, Dynamic Speed Control, 4-Agent Gym Bridge, Overtaking Logic, and Debounced Lap Timer math.
