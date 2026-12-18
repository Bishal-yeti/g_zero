# Guide 03 — Mapping, Global Path Planning & B-Spline Smoothing

Before the car can race autonomously, you need:
1. A 2D occupancy grid map (`.pgm` + `.yaml`) aligned with AutoDRIVE Simulator's `/autodrive/f1tenth_1/ips` frame.
2. A global centerline path (`raw_path.csv`) around the entire circuit.
3. A smooth, collision-checked racing line (`smoothed_path.csv`).

---

## 1. Understand the Unity → AutoDRIVE ROS 2 Coordinate Transform

AutoDRIVE Simulator runs in Unity's left-handed Y-up frame $(x_U, y_U, z_U)$ and publishes position on `/autodrive/f1tenth_1/ips` in ROS 2's right-handed Z-up frame $(x_R, y_R, z_R)$:

$$
\begin{bmatrix} x_R \\ y_R \\ z_R \end{bmatrix} = \begin{bmatrix} +z_U \\ -x_U \\ +y_U \end{bmatrix}
$$

And vehicle heading $\psi$ from `/autodrive/f1tenth_1/imu` quaternion $(q_x, q_y, q_z, q_w)$:

$$
\psi = \operatorname{atan2}\!\left(2(q_w q_z + q_x q_y),\; 1 - 2(q_y^2 + q_z^2)\right)
$$

> **Crucial:** Always verify your live spawn pose by connecting AutoDRIVE Simulator and running:
> ```bash
> source /opt/ros/humble/setup.bash
> ros2 topic echo /autodrive/f1tenth_1/ips --once
> ```

---

## 2. Generate the 2D Occupancy Grid Map (`.pgm` + `.yaml`)

### Option A — Direct `.fbx` Rasterization *(Recommended: 0.00 m Alignment Error)*
- Convert all barrier vertices (and any added gap barriers) from Unity $(x_U, z_U)$ to ROS $(x_R = +z_U,\; y_R = -x_U)$.
- Rasterize at `resolution: 0.05` m/cell (walls = `0`, free space = `254`) into `maps/CustomTrack_IPS.pgm` and `maps/CustomTrack_IPS.yaml`:
  ```yaml
  image: CustomTrack_IPS.pgm
  mode: trinary
  resolution: 0.05
  origin: [-6.5, -10.0, 0.0]
  negate: 0
  occupied_thresh: 0.65
  free_thresh: 0.25
  ```

### Option B — Live SLAM (`slam_toolbox`)
1. **WSL Terminal 1** (Bridge + TF):
   ```bash
   source /opt/ros/humble/setup.bash
   export PYTHONPATH="$HOME/autodrive_ws/venv/lib/python3.10/site-packages:$PYTHONPATH"
   source ~/autodrive_ws/install/setup.bash && source ~/f1tenth_ws/install/setup.bash
   fuser -k 4567/tcp 2>/dev/null || true
   ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py &
   ros2 run f1tenth_global_planner sim_tf_broadcaster_node
   ```
2. **WSL Terminal 2** (SLAM):
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 launch slam_toolbox online_async_launch.py
   ```
3. Launch AutoDRIVE Simulator on Windows, click **Connect**, stay in **Manual** mode, and drive 1–2 slow laps.
4. **WSL Terminal 3** (Save Map):
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 run nav2_map_server map_saver_cli -f maps/CustomTrack_SLAM
   ```

---

## 3. Global Path Planning (Centering-Weighted Dijkstra)

### Step 3.1 — Create a Walled Map Copy (`CustomTrack_walled.pgm/.yaml`)
Draw a thin black virtual wall (`pixel = 0`) across the start straight **just behind your spawn point**. This prevents Dijkstra from taking a short backward path to the goal and forces a complete full-circuit loop.

### Step 3.2 — Run `global_planner_node`
Dijkstra inflates walls by $R_{\text{robot}} = 0.30\text{ m}$ and minimizes centering-weighted cost:

$$
c(i, j) = 1 + w_c \cdot \frac{1}{\max\!\left(d(i, j) - R_{\text{robot}},\; \epsilon\right)}, \qquad w_c = 5.0
$$

Run in WSL (replace `START_X/Y` and `GOAL_X/Y` with free points ~0.5 m ahead of and ~0.5 m behind your virtual wall):
```bash
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash

ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$(pwd)/maps/CustomTrack_walled.yaml" &
until ros2 node list 2>/dev/null | grep -q "/map_server"; do sleep 0.5; done
sleep 0.5
ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate

ros2 run f1tenth_global_planner global_planner_node --ros-args \
  -p algorithm:=dijkstra \
  -p robot_radius:=0.30 \
  -p centering_weight:=5.0 \
  -p start_x:=START_X -p start_y:=START_Y \
  -p goal_x:=GOAL_X -p goal_y:=GOAL_Y
```
This exports `~/f1tenth_waypoints/raw_path.csv`. Copy it into your project's `waypoints/` folder.

---

## 4. Periodic Cubic B-Spline Path Smoothing

Raw grid paths have 0.05 m stair-steps. Use `templates/smooth_bspline.py` to fit a $C^2$-continuous closed periodic cubic B-spline ($N = 450$ points) while verifying wall clearance $\ge 0.24\text{ m}$ against the Euclidean Distance Transform of your map:

$$
\kappa_k = \frac{\left|x'_k y''_k - y'_k x''_k\right|}{\left((x'_k)^2 + (y'_k)^2\right)^{3/2}}
$$

```bash
python3 templates/smooth_bspline.py \
  --map maps/CustomTrack_IPS.yaml \
  --raw waypoints/raw_path.csv \
  --out waypoints/smoothed_path.csv \
  --plot waypoints/waypoints_preview.png
```
Inspect `waypoints/waypoints_preview.png` to verify the green smoothed line stays cleanly centered in every corner and chicane.

---

Next: **[Guide 04 — Controller, Speed Tuning, 10-Lap Run & Rosbags](04_controller_and_execution.md)**
