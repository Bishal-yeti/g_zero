# Guide 04 — Controller Architecture, Speed Tuning, 10-Lap Execution & Rosbags

---

## 1. Controller Architecture (`templates/autodrive_pid_controller.py`)

`AutoDrivePIDController` runs at **`25 Hz`** (`40 ms`) with **`KEEP_LAST, depth=1`** QoS on `/ips`, `/imu`, and `/lidar` so it never steers on stale buffered messages.

### Mathematical Formulation
1. **WebSocket Latency Lead-Prediction ($\Delta t_{\text{lag}} = 0.14\text{ s}$):**
   $$
   \hat{\psi} = \psi + \dot{\psi}\,\Delta t_{\text{lag}}, \qquad
   \hat{x} = x + \hat{v}\cos(\hat{\psi})\,\Delta t_{\text{lag}}, \qquad
   \hat{y} = y + \hat{v}\sin(\hat{\psi})\,\Delta t_{\text{lag}}
   $$
2. **Speed-Scaled Pure Pursuit ($L_{\text{wb}} = 0.33\text{ m}$):**
   $$
   L_d = \operatorname{clip}(0.95 + 0.25\,\hat{v},\; 0.95,\; 1.45)\text{ m}, \qquad
   \delta_{\text{PP}} = \arctan\!\left(\frac{2 L_{\text{wb}}\, y_{\text{loc}}}{x_{\text{loc}}^2 + y_{\text{loc}}^2}\right)
   $$
3. **Yaw-Rate-Error Damping** *(suppresses straight-line S-weaving without fighting turns)*:
   $$
   \dot{\psi}_{\text{des}} = \frac{\hat{v}\tan(\delta_{\text{PP}})}{L_{\text{wb}}}, \qquad
   e_{\dot{\psi}} = \dot{\psi} - \dot{\psi}_{\text{des}}
   $$
4. **Quadratic LiDAR Wall-Guard ($d_{\text{th}} = 0.38\text{ m}$):**
   $$
   b_{\text{LiDAR}} = \operatorname{clip}\!\left(2.2\frac{\max(0,\, d_{\text{th}} - d_R)^2}{d_{\text{th}}} - 2.2\frac{\max(0,\, d_{\text{th}} - d_L)^2}{d_{\text{th}}},\; -0.26,\; +0.26\right)
   $$
5. **Combined Steering Command** *(`+` = LEFT/CCW, `-` = RIGHT/CW through AutoDRIVE bridge)*:
   $$
   u_{\text{steer}} = \operatorname{clip}\!\left(\frac{0.92\,\delta_{\text{PP}} + b_{\text{LiDAR}} - 0.06\,e_{\dot{\psi}}}{0.5236},\; -0.88,\; +0.88\right)
   $$
6. **Curvature-Aware IPS Speed PID:**
   $$
   v_{\text{target}} = \operatorname{clip}\!\left(\frac{1.25}{1 + 1.5\,\kappa_{\max} + 0.45\,|u_{\text{steer}}|},\; 0.85,\; 1.25\right)\text{ m/s}
   $$
   $$
   u_{\text{thr}} = \operatorname{clip}\!\left(0.039\,v_{\text{target}} + 0.024\,(v_{\text{target}} - \hat{v}) + 0.008\int (v_{\text{target}} - \hat{v})\,dt,\; 0.026,\; 0.062\right)
   $$
7. **Safety Latches:** Immediately zeroes throttle & steering if $\min(\text{LiDAR}) < 0.14\text{ m}$ (collision) or upon completing Lap 10/10, and automatically resumes when you click **Reset** in AutoDRIVE Simulator.

---

## 2. Adapting the Controller to Your New Map

Edit only **3 lines** in `templates/autodrive_pid_controller.py`:
1. `csv_path` → path to your new `waypoints/smoothed_path.csv`.
2. `self.spawn_x, self.spawn_y` → your new track's IPS spawn pose (from `ros2 topic echo /autodrive/f1tenth_1/ips --once`).
3. `out_csv` → where to save your 10-lap results CSV.

### Speed Presets
| Preset | `v_target` (`min..max`) | `thr_cmd` clamp | `lookahead` (`min..max`) | Use Case |
| :--- | :---: | :---: | :---: | :--- |
| **Safe 10-Lap Default** | `0.85 – 1.25 m/s` | `0.026 – 0.062` | `0.95 – 1.45 m` | 10/10 zero-collision stability |
| **Balanced Race** | `1.00 – 1.60 m/s` | `0.030 – 0.075` | `1.10 – 1.70 m` | Faster laps with moderate slip |
| **Fastest Lap** | `1.15 – 2.00 m/s` | `0.035 – 0.095` | `1.25 – 1.95 m` | Single-lap qualifying (set `kd_yaw = 0.10`) |

---

## 3. Step-by-Step Execution Commands (4 Terminals + Windows)

### WSL Terminal 1 — AutoDRIVE Bridge + TF Broadcaster
```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$HOME/autodrive_ws/venv/lib/python3.10/site-packages:$PYTHONPATH"
source ~/autodrive_ws/install/setup.bash
source ~/f1tenth_ws/install/setup.bash
fuser -k 4567/tcp 2>/dev/null || true
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py &
ros2 run f1tenth_global_planner sim_tf_broadcaster_node
```
- Frees port `4567`, starts the Socket.IO ↔ ROS 2 bridge (headless), and broadcasts `map -> f1tenth_1` TF from `/ips` + `/imu`.

### WSL Terminal 2 — Autonomous Controller
```bash
source /opt/ros/humble/setup.bash
python3 templates/autodrive_pid_controller.py
```

### WSL Terminal 3 — Live Telemetry GUI Window
```bash
source /opt/ros/humble/setup.bash
python3 templates/live_telemetry_gui.py
```
- Opens a standalone Tkinter window showing Lap `X/10`, Speed, Current/Best Lap Time, Throttle, Steering, Min Clearance, Collisions, and Lap Times table.

### WSL Terminal 4 — Record ROS 2 Bag *(Optional)*
```bash
source /opt/ros/humble/setup.bash
ros2 bag record -o rosbags/custom_track_10laps \
  /autodrive/f1tenth_1/lidar /autodrive/f1tenth_1/ips /autodrive/f1tenth_1/imu \
  /autodrive/f1tenth_1/speed /autodrive/f1tenth_1/throttle_command \
  /autodrive/f1tenth_1/steering_command /tf
```
- Press `Ctrl + C` after Lap 10 completes to close the `.db3` file cleanly.

### Windows PowerShell — Launch AutoDRIVE Simulator
```powershell
& "E:\AutoDRIVE_CustomTrack_Windows\AutoDRIVE Simulator.exe" -force-d3d11 -screen-fullscreen 0 -screen-width 1280 -screen-height 720
```
1. Arrange **AutoDRIVE Simulator** (left) and **Live Telemetry GUI** (right) with no overlap.
2. In AutoDRIVE: switch to **Trackcam**, click **Connect**, switch to **Autonomous**, start screen recording (`Win + Alt + R` or OBS), and click **Reset**.

---

## 4. Replay Your ROS 2 Bag in RViz2

### WSL Terminal 1 — Map Server (Waits Until Ready) + Static Lidar TF + RViz2
```bash
source /opt/ros/humble/setup.bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$(pwd)/maps/CustomTrack_IPS.yaml" &
until ros2 node list 2>/dev/null | grep -q "/map_server"; do sleep 0.5; done
sleep 0.5
ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate
ros2 run tf2_ros static_transform_publisher 0 0 0.1 0 0 0 f1tenth_1 lidar &
rviz2
```

### WSL Terminal 2 — Bag Info + Replay
```bash
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/custom_track_10laps
ros2 bag play rosbags/custom_track_10laps --rate 2.0 --read-ahead-queue-size 5000
```

---

Next: **[Guide 05 — Troubleshooting & Publishing to GitHub](05_troubleshooting_and_github.md)** · **[Guide 06 — Editing & Tuning the PID Controller](06_pid_controller_editing_and_tuning.md)**
