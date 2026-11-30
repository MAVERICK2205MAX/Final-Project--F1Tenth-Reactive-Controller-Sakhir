# F1TENTH Sakhir — Video Recording & On-Camera ROS 2 Bag Guide

## 1. OBS Studio Settings (1920×1080, 1 Take)
- **Base (Canvas) Resolution:** `1920x1080`
- **Output (Scaled) Resolution:** `1920x1080`
- **FPS:** `30`
- **Recording Format:** `Matroska Video (.mkv)` with **Settings → Advanced → Recording → Automatically remux to mp4** enabled
- **Hotkeys:** `F9` = Start Recording, `F10` = Stop Recording
- **Audio:** Mute Desktop Audio & Mic/Aux

---

## 2. Exact Launch Order

### Terminal 1 — Start Live Simulation
```bash
pkill -f "rviz2|lap_timer_hud|multi_agent_gym_bridge|ftg_controller|ros2" || true
cd ~/f1tenth_final
runsim
```

### Terminal 2 — Start On-Camera Rosbag Demo
```bash
cd ~/f1tenth_final
./src/f1tenth_sakhir_ftg/scripts/video_demo_rosbag.sh
```

### Terminal 3 (Optional) — Arrange Windows for 1920×1080
```bash
cd ~/f1tenth_final
./src/f1tenth_sakhir_ftg/scripts/arrange_video_windows.sh
```
*(Requires `wmctrl`: `sudo apt install -y wmctrl`)*

---

## 3. On-Camera Recording Flow
1. Press **`F9`** in OBS to start recording.
2. Let the 4-robot race run all **10 laps** (`1/10 -> 10/10`) with **0 collisions** and EGO overtaking `OPP 1`, `OPP 2`, `OPP 3`.
3. In **Terminal 2**, press **`Ctrl + C`** to stop `ros2 bag record` — the script automatically runs `ls -lh f1tenth_run_01` and `ros2 bag info f1tenth_run_01`.
4. Pause briefly so the bag duration, message count, topics, and types are clearly readable.
5. In **Terminal 1**, press **`Ctrl + C`** to stop the live simulation.
6. In **Terminal 2**, press **`ENTER`** to start `ros2 bag play f1tenth_run_01 --rate 0.5` and record 15–20s of smooth half-speed replay in RViz2.
7. Press **`Ctrl + C`** in Terminal 2, then **`F10`** in OBS to stop recording.

---

## 4. Rubric Visibility Checklist
- [ ] Sakhir track + 5 static obstacles visible in RViz2
- [ ] 4-robot 5.00m starting formation + EGO overtaking all 3 opponents
- [ ] Telemetry HUD visible: `ISLAM KAZI MD MAJHARUL (20251588)`, lap counter `1/10 -> 10/10`, live timer, fastest lap, `0` collisions
- [ ] Terminal 2 visible: `ros2 bag record -a -o f1tenth_run_01`, `ros2 bag info f1tenth_run_01`, and `ros2 bag play f1tenth_run_01 --rate 0.5`

---

## 5. Upload & Update `README.md`
1. (Optional) Compress/speed up the `.mp4` with:
   ```bash
   ./src/f1tenth_sakhir_ftg/scripts/compress_video.sh ~/Videos/your_recording.mp4
   ```
2. Upload the `.mp4` to **YouTube (Unlisted)** or **Google Drive (Anyone with the link)**.
3. Paste the video link at the top of `README.md`, then commit & push to GitHub:
   ```bash
   cd ~/f1tenth_final
   git add README.md
   git commit -m "Add final competition video submission link"
   git push origin main
   ```
