# Guide 06 — Complete Procedure to Edit & Tune the PID / Pure Pursuit Controller

Getting an autonomous F1TENTH controller to complete **10/10 collision-free laps consistently** in AutoDRIVE Simulator is notoriously tricky because crashes rarely come from a single PID gain — they come from coordinate mismatches, bridge freezes, lookahead geometry on hairpins, and AutoDRIVE's `CAWB` brake-lock behavior.

This guide gives you the **exact step-by-step engineering procedure**, **what to check before touching any gain**, **every parameter you can edit and what it does**, and a **symptom-to-fix diagnostic table** grounded in live telemetry.

---

## Step 1 — Pre-Flight Checks (DO THIS BEFORE TOUCHING ANY PID GAIN!)

**90% of "the PID controller keeps crashing at Turn 1" failures are NOT PID gain bugs.** Always verify these 5 things first:

### 1.1 Verify Coordinate & Orientation Alignment
Run the controller and check the very first startup log line:
```text
Locked spawn at IPS (3.96, 2.79) | nearest waypoint dist=0.11m
```
- **Pass:** `nearest waypoint dist < 0.25 m` AND the car's spawn `yaw` matches `waypoints[0]` heading within `±10°`.
- **Fail (`dist > 0.5 m` or car steers straight into Turn 1 wall):**
  - Your map was **rotated (e.g., 180° in GIMP)**, **rescaled**, or saved in `slam_map` frame instead of Unity's `map`/IPS frame.
  - **Fix:** Never guess — overlay your waypoints on `scanned_map.pgm` (or directly on the `.fbx` colliders using `x_ros = +z_fbx, y_ros = +x_fbx`) and verify the spawn arrow sits in the middle of the corridor pointing along `idx 0 -> 1 -> 2`.

### 1.2 Verify Waypoint Physical Feasibility
Check the track's curvature and clearance in the waypoint preview before driving:
- **F1TENTH minimum turning radius:** With wheelbase $L = 0.324\text{ m}$ and max steering $\delta_{\max} = 30^\circ$:
  $$R_{\min} = \frac{L}{\tan(30^\circ)} \approx 0.56\text{ m} \implies \kappa_{\max} \approx 1.78\text{ m}^{-1}$$
- **Rule:** Keep your waypoints' `min_clearance >= 0.40 m` and `p95_curvature <= 1.50 1/m`. If a hairpin is sharper than $R = 0.56\text{ m}$, **no PID gain can make the car turn tighter than its steering lock** — widen the waypoint arc first.

### 1.3 Patch the AutoDRIVE ROS 2 Bridge (Eliminates Random Mid-Lap Crashes!)
If the car drives 2–3 clean laps and then suddenly slams into a wall, check your controller logs for **repeated identical `pos` and `yaw` lines** lasting 2–10 seconds. That is a **bridge freeze**, not a controller bug.

Apply these two mandatory patches in `~/autodrive_ws/src/autodrive_f1tenth/autodrive_f1tenth/` and rebuild with `colcon build --packages-select autodrive_f1tenth --symlink-install`:

1. **Lazy Camera Decoding (`autodrive_incoming_bridge.py`):** Only decode `V1 Front Camera Image` when a node is actually subscribed (eliminates ~90% of bridge CPU load & Socket.IO stalls):
   ```python
   if publishers['pub_front_camera'].get_subscription_count() > 0 and "V1 Front Camera Image" in data:
       front_camera_image = np.asarray(Image.open(BytesIO(base64.b64decode(data["V1 Front Camera Image"]))))
       publish_camera_images(front_camera_image)
   ```
2. **Atomic Config Write (`autodrive_outgoing_bridge.py`):** Prevents `incoming_bridge` from reading a half-written `api_config.ini`:
   ```python
   tmp_cfg = package_share_directory + '/api_config.ini.tmp'
   with open(tmp_cfg, 'w') as configfile:
       api_config.write(configfile)
   os.replace(tmp_cfg, package_share_directory + '/api_config.ini')
   ```

### 1.4 Always Use Zero-Lag QoS (`depth=1`)
In ROS 2, `depth=10` or `depth=20` queues up stale `/ips`, `/imu`, and `/lidar` messages whenever CPU spikes, introducing 1–4 seconds of lethal steering lag. Always keep:
```python
latest_qos = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
)
```

### 1.5 Understand AutoDRIVE's Steering Sign & Brake-Lock Behavior
- **Steering Sign:** Through `autodrive_outgoing_bridge`, **`+steering_command` turns LEFT (CCW, increases ROS yaw)** and **`-steering_command` turns RIGHT (CW, decreases ROS yaw)**.
- **`CAWB` Brake-Lock Trap:** In AutoDRIVE's `VehicleController.cs`, when `brakeType == CAWB` and `throttle_command == 0.0`, Unity applies **`BrakeTorque = MotorTorque` (428 N·m)** — an instant all-wheel lockup! Therefore:
  - **While driving:** Keep `min_thr >= 0.012` so the car coasts smoothly into corners without locking up.
  - **When stopping (collision / watchdog / lap 10):** Publish `throttle_command = 0.0` to engage full emergency braking.

---

## Step 2 — Anatomy of `templates/autodrive_pid_controller.py` (What to Edit & Where)

Every tunable section in `templates/autodrive_pid_controller.py` is organized cleanly into 6 blocks:

### Block A — Waypoints File & Base Speed Limits (`__init__`)
```python
default_csv = "/home/yeti/autodrive_ws/waypoints/track1_ips_waypoints.csv"
self.v_straight = 1.30   # Straight-line target speed (m/s)
self.v_min = 0.72        # Tight-hairpin target speed (m/s)
self.wheelbase = 0.324   # F1TENTH wheelbase (m)
self.max_steer = 0.5236  # 30 deg in radians
```
- **To switch tracks:** Pass the CSV as a CLI argument (`python3 autodrive_pid_controller.py /path/to/waypoints.csv`) or change `default_csv`. Spawn position is **auto-locked** on the first `/ips` sample.
- **To change overall pace:** Adjust `self.v_straight` (`1.10` = ultra-safe, `1.30` = proven 10/10 default, `1.60+` = fast race) and `self.v_min` (`0.65–0.85`).

### Block B — Windowed Nearest-Waypoint Search (`_find_nearest_idx`)
```python
win = [(self.last_idx + k) % self.n_pts for k in range(-20, 45)]
```
- **Why it matters:** On tracks with closely spaced parallel corridors (like Track 1's 1.6 m separation), global `argmin` can jump to the opposite lane!
- **When to edit:** If your waypoint spacing is finer than `0.10 m` (e.g., `0.05 m`), double the window to `range(-40, 90)`.

### Block C — Latency Lead Prediction (`control_loop` Step 1)
```python
dt_lag = 0.12  # seconds
yaw_p = wrap_angle(self.yaw + self.yaw_rate * dt_lag)
x_p = self.x + self.v_est * math.cos(yaw_p) * dt_lag
y_p = self.y + self.v_est * math.sin(yaw_p) * dt_lag
```
- **What it does:** Projects the car forward by `0.12 s` to cancel Windows Unity ↔ WSL2 Socket.IO round-trip latency.
- **How to tune:**
  - Car turns **too late** on corner entry (overshoots outside wall) → increase `dt_lag` slightly (`0.12 → 0.16`).
  - Car turns **too early** or twitches on straights → decrease `dt_lag` (`0.12 → 0.08`).

### Block D — Curvature-Adaptive Pure Pursuit + Yaw-Rate Damping (`control_loop` Step 3)
```python
look_k = max(self.curv[(idx + k) % self.n_pts] for k in range(0, 18))
base_ld = 0.90 + 0.20 * self.v_est
lookahead = float(np.clip(base_ld / (1.0 + 0.45 * look_k), 0.62, 1.25))
...
steer_ros = 0.95 * pp_angle + self.lidar_bias_left - 0.05 * yr_err
steer_cmd = float(np.clip(steer_ros / self.max_steer, -0.95, 0.95))
steer_cmd = 0.68 * steer_cmd + 0.32 * self.prev_steer
```
| Parameter | Default | Increase Effect | Decrease Effect |
| :--- | :---: | :--- | :--- |
| `lookahead` min (`0.62 m`) | `0.62` | Smoother, but cuts inside hairpin apexes | Tracks tight 180° hairpins more faithfully |
| `lookahead` max (`1.25 m`) | `1.25` | Very calm on high-speed straights | Sharper lane centering on straights |
| Curvature shrink (`0.45`) | `0.45` | Shrinks lookahead harder in hairpins | Keeps longer lookahead in curves |
| Pure Pursuit gain (`0.95`) | `0.95` | Stronger turn-in (risk of S-weaving if `>1.1`) | Softer turn-in (risk of wide drift if `<0.8`) |
| Yaw-rate damping (`0.05`) | `0.05` | Stronger straight-line stability (`0.06–0.08` for fast pace) | Quicker initial turn-in |
| Steering LPF (`0.68 / 0.32`) | `0.68` | More responsive, less phase lag | Smoother steering, slightly more lag |

### Block E — Quadratic LiDAR Wall-Guard (`lidar_cb`)
```python
thresh = 0.42
if d_right < thresh:
    e = thresh - d_right
    bias += 2.2 * e * e / thresh
if d_left < thresh:
    e = thresh - d_left
    bias -= 2.2 * e * e / thresh
self.lidar_bias_left = float(np.clip(bias, -0.28, 0.28))
```
- **Why quadratic:** When `d_left` and `d_right > 0.42 m`, `bias = 0.0` (zero interference with Pure Pursuit!). If the car drifts closer than `0.42 m` to a wall, the repulsion ramps up smoothly as $e^2$.
- **How to tune:**
  - On **very narrow corridors** (total width `< 1.0 m`), lower `thresh` to `0.32–0.35 m` so left and right walls don't push against each other.
  - If the car **grazes apex barriers**, raise `thresh` to `0.45 m` or gain from `2.2 → 2.6`.

### Block F — Curvature-Aware Speed PID & Throttle Clamps (`control_loop` Step 4)
```python
look_k_spd = max(self.curv[(idx + k) % self.n_pts] for k in range(0, 24))
v_target = self.v_straight / (1.0 + 0.65 * look_k_spd + 0.35 * abs(steer_cmd))
v_target = float(np.clip(v_target, self.v_min, self.v_straight))
if self.min_front < 0.95:
    v_target = min(v_target, 0.65)

v_err = v_target - self.v_est
self.speed_int = float(np.clip(self.speed_int + v_err * 0.04, -0.3, 0.3))
thr_cmd = 0.039 * v_target + 0.026 * v_err + 0.008 * self.speed_int
thr_cmd = float(np.clip(thr_cmd, 0.014, 0.064))
thr_cmd = float(np.clip(thr_cmd, self.prev_thr - 0.014, self.prev_thr + 0.014))
```
| Parameter | Default | Role & How to Edit |
| :--- | :---: | :--- |
| `look_k_spd` window (`24` pts = `2.4 m`) | `24` | How far ahead to spot a hairpin and start slowing down. Increase to `30–35` when raising `v_straight > 1.6 m/s`. |
| Feedforward (`0.039`) | `0.039` | Steady-state throttle per `m/s` for Unity `MotorTorque = 428`. If your Unity prefab uses `MotorTorque = 85.6` (5× weaker), multiply feedforward & clamps by `~3–4×`. |
| `kp_speed` (`0.026`) / `ki_speed` (`0.008`) | `0.026 / 0.008` | Corrects speed error smoothly without integral windup. |
| `min_thr` (`0.014`) | `0.014` | **Never set to `0.0`** during driving (triggers CAWB brake lock). |
| `max_thr` (`0.064`) | `0.064` | Hard safety ceiling so the car can never rocket to `3.5+ m/s` and spin out. Raise to `0.078` for `v_straight = 1.6 m/s`. |

### Block G — Safety Watchdogs (`control_loop` Step 0 & `lidar_cb`)
1. **Stale-IPS Watchdog (`ips_age > 0.35 s`):** Immediately sends `thr = 0.0, str = 0.0` until fresh `/ips` packets return. Never disable this!
2. **Collision Stop (`m_all < 0.16 m`):** Latches stop on wall contact; unlatches automatically when you click **Reset** in AutoDRIVE.
3. **Stuck-Wall Detector (`min_front < 0.28 m` and `v_est < 0.05` for `> 1.5 s`):** Stops the car if it wedges against a barrier without reaching `0.16 m`.
4. **10-Lap Auto-Stop (`lap_count >= 10`):** Stops automatically and saves all 10 lap times to CSV.

---

## Step 3 — Iterative Tuning Workflow (How to Tune Fast Without Guessing)

Always follow this **exact order** — change **one variable at a time** and watch the live terminal log:
```text
idx=245 pos=(-1.88,+3.27) yaw=-12.8 v=0.47/0.72 ld=0.63 pp=-21.7 L/R/F=1.16/1.53/1.14 str=-0.70 thr=0.037 clr=0.49m col=0 laps=9
```

1. **Stage 1 — Crawl Speed Validation (`v_straight = 0.90, v_min = 0.60, max_thr = 0.050`):**
   - Run 2 laps. Verify `min_clr > 0.35 m` on every single turn and confirm `idx` progresses monotonically from `0` to `N-1` without jumping.
   - If it crashes at crawl speed, the problem is **waypoints / alignment / steering sign**, NOT speed PID!
2. **Stage 2 — Corner & Hairpin Tuning:**
   - Check `L/R/F` in the tightest hairpins.
   - Clipping the **inside** wall? Shorten hairpin `lookahead` min (`0.62 → 0.55`) or widen the waypoint apex.
   - Drifting into the **outside** wall? Lower `v_min` (`0.72 → 0.62`), increase braking lookahead (`24 → 30` pts), or increase `dt_lag` (`0.12 → 0.15`).
3. **Stage 3 — Straight-Line Speed & Damping:**
   - Raise `v_straight` in `+0.15 m/s` steps (`1.10 → 1.30 → 1.50 → 1.65`) and `max_thr` slightly (`0.064 → 0.075`).
   - If the car weaves left-right on straights, raise `lookahead` max (`1.25 → 1.45`) and yaw-rate damping (`0.05 → 0.07`).
4. **Stage 4 — 10-Lap Endurance Verification:**
   - Run a full uninterrupted **10-lap run**. Confirm `collisions = 0`, `min_clr >= 0.25 m`, and consistent lap times across all 10 laps.

---

## Step 4 — Symptom → Root Cause → Exact Fix Cheatsheet

| What You See in Simulator / Logs | Root Cause | Exact Fix |
| :--- | :--- | :--- |
| Crashes immediately before Turn 1 (`d_wp0 > 0.5 m` or wrong turn direction) | Map rotated/shifted vs live `/ips`, or reversed waypoint order | Verify live `/ips` & `/imu` vs `waypoints[0]`; regenerate waypoints on exact IPS-aligned map |
| Drives 2–3 clean laps, then suddenly slams into a wall; logs show identical `pos` for 2–10 s | Bridge froze (camera JPEG decode or `api_config.ini` race) | Apply Step 1.3 bridge patches + rebuild `autodrive_f1tenth` + keep `ips_age > 0.35 s` watchdog |
| `[WATCHDOG] IPS stale (0.36s)` appears briefly, car pauses and resumes cleanly | Momentary Windows/WSL Socket.IO hiccup (working as designed!) | No action needed unless frequent; close heavy background apps or set Unity to **Low Quality** |
| Cuts across the inside barrier of a 180° hairpin | Lookahead too long for hairpin radius | Lower `lookahead` min (`0.62 → 0.55`) or increase curvature shrink (`0.45 → 0.60`) |
| Car oscillates / S-weaves down straightaways | Lookahead too short, `dt_lag` too high, or `kp_pp` too high | Raise `lookahead` max (`1.25 → 1.45`), increase yaw damping (`0.05 → 0.07`), lower `pp` gain (`0.95 → 0.88`) |
| Car understeers wide into the outside wall of a turn | Entering corner too fast or `dt_lag` too small | Increase `look_k_spd` window (`24 → 32` pts), lower `v_min`, or raise `dt_lag` (`0.12 → 0.15`) |
| Car jerks/stops abruptly when slowing down for a corner | `thr_cmd` hit `0.0`, triggering `CAWB` full brake lock | Ensure `thr_cmd` lower clamp is `>= 0.012` during normal driving |
| Car rockets to `3.5+ m/s` and spins out immediately | `max_thr` too high for `MotorTorque = 428` | Keep `max_thr <= 0.068` for `1.3 m/s` (`<= 0.085` for `1.7 m/s`) |
| Car barely moves (`v < 0.2 m/s` at `thr = 0.06`) | Unity `F1TENTH` prefab has `MotorTorque = 85.6` instead of `428` | Scale feedforward (`0.039 → 0.14`) and `max_thr` (`0.064 → 0.25`) |
| `idx` suddenly jumps by `> 100` in the middle of a lap | Global nearest-point search grabbed a parallel corridor | Keep windowed search (`range(-20, 45)`) in `_find_nearest_idx` |

---

Back to **[Guide 04 — Controller Architecture & Execution](04_controller_and_execution.md)** or **[README](../README.md)**.
