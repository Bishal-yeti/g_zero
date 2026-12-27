#!/usr/bin/env python3
"""
AutoDRIVE F1TENTH Controller v8 (Track 1 IPS-Aligned — Zero-Collision 10-Lap Controller):
  - Uses exact Unity IPS-aligned Track1 waypoints (~/autodrive_ws/waypoints/track1_ips_waypoints.csv)
  - Windowed nearest-waypoint search (prevents corridor jumping on closely spaced parallel lanes)
  - Exact Menger curvature (true 1/R) for accurate corner braking & adaptive lookahead
  - Adaptive curvature-aware Pure Pursuit (0.62m on 180-deg hairpins, up to 1.25m on straights)
  - 0.12s latency lead compensation + yaw-rate error damping + quadratic LiDAR wall-guard (< 0.42m)
  - Smooth non-locking speed PID (0.72..1.35 m/s, throttle 0.014..0.064; never triggers CAWB brake lock mid-corner)
  - Zero-lag QoS (depth=1) on all topics; auto-stop on collision (< 0.14m) or after 10 clean laps
  - Clean Reset detection when returning to spawn; saves 10-lap summary CSV
"""
import csv
import math
import sys
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class AutoDrivePIDController(Node):
    def __init__(self):
        super().__init__("autodrive_pid_controller")
        default_csv = "/home/yeti/autodrive_ws/waypoints/track1_ips_waypoints.csv"
        csv_path = Path(sys.argv[1] if len(sys.argv) > 1 else default_csv)
        if not csv_path.exists():
            raise FileNotFoundError(f"Waypoints CSV not found: {csv_path}")

        xs, ys = [], []
        with csv_path.open() as f:
            for row in csv.DictReader(f):
                xs.append(float(row["x"]))
                ys.append(float(row["y"]))
        self.wx = np.array(xs, dtype=np.float64)
        self.wy = np.array(ys, dtype=np.float64)
        self.n_pts = len(self.wx)

        # Exact geometric Menger curvature (true 1/R in 1/m)
        p_prev = np.column_stack([np.roll(self.wx, 1), np.roll(self.wy, 1)])
        p_cur = np.column_stack([self.wx, self.wy])
        p_next = np.column_stack([np.roll(self.wx, -1), np.roll(self.wy, -1)])
        a = np.hypot(p_cur[:, 0] - p_prev[:, 0], p_cur[:, 1] - p_prev[:, 1])
        b = np.hypot(p_next[:, 0] - p_cur[:, 0], p_next[:, 1] - p_cur[:, 1])
        c = np.hypot(p_next[:, 0] - p_prev[:, 0], p_next[:, 1] - p_prev[:, 1])
        area2 = np.abs(
            (p_cur[:, 0] - p_prev[:, 0]) * (p_next[:, 1] - p_prev[:, 1])
            - (p_cur[:, 1] - p_prev[:, 1]) * (p_next[:, 0] - p_prev[:, 0])
        )
        self.curv = 2.0 * area2 / np.maximum(a * b * c, 1e-9)

        # Pose & velocity state
        self.x = None
        self.y = None
        self.prev_x = None
        self.prev_y = None
        self.prev_ips_t = None
        self.v_est = 0.0

        self.yaw = None
        self.prev_yaw = None
        self.prev_imu_t = None
        self.yaw_rate = 0.0

        # Tracking & LiDAR state
        self.last_idx = None
        self.lidar_bias_left = 0.0
        self.min_front = 5.0
        self.d_left = 2.0
        self.d_right = 2.0
        self.min_clear_lap = 99.0
        self.last_m_all = 2.0
        self.collisions = 0
        self.in_col = False
        self.stopped = False
        self.completed_10 = False
        self.stop_reason = ""

        # Actuator filter & speed PID state
        self.prev_thr = 0.0
        self.prev_steer = 0.0
        self.speed_int = 0.0
        self._tick = 0
        self._stale_active = False
        self._stuck_since = None

        # Lap tracking (locks onto first IPS sample as spawn)
        self.spawn_x = None
        self.spawn_y = None
        self.left_start = False
        self.lap_count = 0
        self.lap_start = None
        self.lap_times = []

        # Speed tuning (easy to adjust at the top of __init__):
        # Safe/proven default: v_straight=1.30 m/s, v_min=0.72 m/s
        self.v_straight = 1.30
        self.v_min = 0.72
        self.wheelbase = 0.324
        self.max_steer = 0.5236  # 30 deg

        latest_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.steer_pub = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", latest_qos)
        self.thr_pub = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", latest_qos)

        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.ips_cb, latest_qos)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.imu_cb, latest_qos)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.lidar_cb, latest_qos)

        self.create_timer(0.04, self.control_loop)  # 25 Hz
        self.get_logger().info(
            f"AutoDrivePIDController v8 ready | {self.n_pts} pts from {csv_path} | "
            f"max_curv={self.curv.max():.2f} 1/m | v={self.v_min:.2f}..{self.v_straight:.2f} m/s | depth=1 zero-lag"
        )

    def _reset_run_state(self, now: float, nx: float, ny: float):
        self.prev_thr = 0.0
        self.prev_steer = 0.0
        self.v_est = 0.0
        self.yaw_rate = 0.0
        self.speed_int = 0.0
        self.last_idx = None
        self.left_start = False
        self.lap_start = now
        self.lap_count = 0
        self.lap_times = []
        self.collisions = 0
        self.in_col = False
        self.stopped = False
        self.completed_10 = False
        self.stop_reason = ""
        self.min_clear_lap = 99.0
        self._stale_active = False
        self._stuck_since = None
        self.get_logger().info(f"=== RESET at spawn ({nx:.2f}, {ny:.2f}) — counters zeroed & running ===")

    def ips_cb(self, msg: Point):
        now = time.monotonic()
        nx, ny = float(msg.x), float(msg.y)
        if self.spawn_x is None:
            self.spawn_x, self.spawn_y = nx, ny
            d_wp0 = float(np.min(np.hypot(self.wx - nx, self.wy - ny)))
            self.get_logger().info(
                f"Locked spawn at IPS ({nx:.2f}, {ny:.2f}) | nearest waypoint dist={d_wp0:.2f}m"
            )
            if d_wp0 > 1.0:
                self.get_logger().warn(
                    f"WARNING: Spawn ({nx:.2f}, {ny:.2f}) is {d_wp0:.2f}m from waypoints! Check map/CSV alignment."
                )

        d_spawn = math.hypot(nx - self.spawn_x, ny - self.spawn_y)

        if self.prev_x is not None and self.prev_ips_t is not None:
            dt = now - self.prev_ips_t
            dist = math.hypot(nx - self.prev_x, ny - self.prev_y)
            jumped_to_spawn = (dist > 0.4 and d_spawn < 0.5)
            reset_from_stop = (self.stopped and not self.completed_10 and d_spawn < 0.40 and self.last_m_all > 0.25)
            if jumped_to_spawn or reset_from_stop:
                self._reset_run_state(now, nx, ny)
            elif dt > 0.005 and dist < max(2.0, 6.0 * dt):
                inst_v = dist / dt
                self.v_est = 0.65 * self.v_est + 0.35 * min(inst_v, 8.0)
        else:
            self.lap_start = now

        if not self.left_start and d_spawn > 3.5:
            self.left_start = True
        if self.left_start and d_spawn < 1.25 and self.lap_start is not None and (now - self.lap_start) > 12.0:
            lt = now - self.lap_start
            self.lap_count += 1
            self.lap_times.append(lt)
            best = min(self.lap_times)
            self.lap_start = now
            self.left_start = False
            self.get_logger().info(
                f"*** LAP {self.lap_count}/10 COMPLETED | time={lt:.2f}s | best={best:.2f}s | "
                f"min_clr={self.min_clear_lap:.2f}m | collisions={self.collisions} ***"
            )
            if self.lap_count >= 10:
                out_csv = Path("/home/yeti/autodrive_ws/waypoints/track1_10laps_times.csv")
                with out_csv.open("w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["lap", "lap_time_s", "best_lap_s", "collisions", "min_clearance_m"])
                    for i, t in enumerate(self.lap_times, 1):
                        w.writerow([i, f"{t:.3f}", f"{best:.3f}", self.collisions, f"{self.min_clear_lap:.3f}"])
                self.stopped = True
                self.completed_10 = True
                self.stop_reason = f"10/10 LAPS COMPLETED (best={best:.2f}s, collisions={self.collisions})"
                self.steer_pub.publish(Float32(data=0.0))
                self.thr_pub.publish(Float32(data=0.0))
                self.get_logger().info(f"=== {self.stop_reason} — CAR STOPPED & SAVED TO {out_csv} ===")

        self.prev_x, self.prev_y, self.prev_ips_t = nx, ny, now
        self.x, self.y = nx, ny

    def imu_cb(self, msg: Imu):
        now = time.monotonic()
        q = msg.orientation
        nyaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if self.prev_yaw is not None and self.prev_imu_t is not None:
            dt = now - self.prev_imu_t
            if dt > 0.005:
                inst_yr = wrap_angle(nyaw - self.prev_yaw) / dt
                if abs(inst_yr) < 12.0:
                    self.yaw_rate = 0.55 * self.yaw_rate + 0.45 * inst_yr
        self.prev_yaw, self.prev_imu_t = nyaw, now
        self.yaw = nyaw

    def lidar_cb(self, msg: LaserScan):
        r = np.array(msg.ranges, dtype=np.float32)
        n = len(r)
        if n < 20:
            return
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
        valid = np.isfinite(r) & (r > 0.05) & (r < 10.0)
        if not np.any(valid):
            return

        m_all = float(r[valid].min())
        self.last_m_all = m_all
        if m_all < self.min_clear_lap:
            self.min_clear_lap = m_all

        if m_all < 0.16:
            if not self.in_col:
                self.collisions += 1
                self.in_col = True
                if not self.stopped:
                    self.stopped = True
                    self.stop_reason = f"COLLISION DETECTED (min_clr={m_all:.3f}m at lap {self.lap_count})"
                    self.steer_pub.publish(Float32(data=0.0))
                    self.thr_pub.publish(Float32(data=0.0))
                    self.get_logger().warn(f"!!! {self.stop_reason} — STOPPING CAR IMMEDIATELY !!!")
        else:
            self.in_col = False

        front_m = valid & (np.abs(angles) < math.radians(18))
        self.min_front = float(np.percentile(r[front_m], 10)) if np.any(front_m) else 5.0

        # Quadratic LiDAR wall-guard (keeps tires cleanly off walls without oscillating in lane center)
        left_m = valid & (angles > math.radians(20)) & (angles < math.radians(80))
        right_m = valid & (angles < -math.radians(20)) & (angles > -math.radians(80))
        d_left = float(np.percentile(r[left_m], 12)) if np.any(left_m) else 2.0
        d_right = float(np.percentile(r[right_m], 12)) if np.any(right_m) else 2.0
        self.d_left, self.d_right = d_left, d_right

        bias = 0.0
        thresh = 0.42
        if d_right < thresh:
            e = thresh - d_right
            bias += 2.2 * e * e / thresh
        if d_left < thresh:
            e = thresh - d_left
            bias -= 2.2 * e * e / thresh
        self.lidar_bias_left = float(np.clip(bias, -0.28, 0.28))

    def _find_nearest_idx(self, x_p: float, y_p: float) -> int:
        if self.last_idx is not None:
            win = [(self.last_idx + k) % self.n_pts for k in range(-20, 45)]
            d_win = [math.hypot(self.wx[i] - x_p, self.wy[i] - y_p) for i in win]
            b = int(np.argmin(d_win))
            if d_win[b] < 1.8:
                self.last_idx = win[b]
                return self.last_idx
        idx = int(np.argmin(np.hypot(self.wx - x_p, self.wy - y_p)))
        self.last_idx = idx
        return idx

    def control_loop(self):
        if self.x is None or self.yaw is None or self.prev_ips_t is None:
            return
        if self.stopped:
            self.steer_pub.publish(Float32(data=0.0))
            self.thr_pub.publish(Float32(data=0.0))
            return

        # 0. Stale-data safety watchdog: if bridge/IPS freezes > 0.35 s, IMMEDIATELY brake so car never drives blind!
        now = time.monotonic()
        ips_age = now - self.prev_ips_t
        if ips_age > 0.35:
            self.steer_pub.publish(Float32(data=0.0))
            self.thr_pub.publish(Float32(data=0.0))
            self.v_est = 0.0
            self.speed_int = 0.0
            self.prev_thr = 0.0
            if not self._stale_active:
                self._stale_active = True
                self.get_logger().warn(f"[WATCHDOG] IPS stale ({ips_age:.2f}s) — braking to 0 until fresh telemetry resumes!")
            return
        elif self._stale_active:
            self._stale_active = False
            self.get_logger().info("[WATCHDOG] Fresh IPS telemetry resumed — continuing smoothly.")

        # 0b. Stuck-against-wall detector (catches wedge at 0.16..0.28m without grinding)
        if self.min_front < 0.28 and self.v_est < 0.05 and self.prev_thr > 0.025:
            if self._stuck_since is None:
                self._stuck_since = now
            elif (now - self._stuck_since) > 1.5:
                self.collisions += 1
                self.stopped = True
                self.stop_reason = f"STUCK/WALL CONTACT (front={self.min_front:.2f}m, v={self.v_est:.2f}m/s at lap {self.lap_count})"
                self.steer_pub.publish(Float32(data=0.0))
                self.thr_pub.publish(Float32(data=0.0))
                self.get_logger().warn(f"!!! {self.stop_reason} — STOPPING CAR IMMEDIATELY !!!")
                return
        else:
            self._stuck_since = None

        # 1. Lead-predict pose by 0.12 s to cancel WSL<->Unity Socket.IO latency
        dt_lag = 0.12
        yaw_p = wrap_angle(self.yaw + self.yaw_rate * dt_lag)
        x_p = self.x + self.v_est * math.cos(yaw_p) * dt_lag
        y_p = self.y + self.v_est * math.sin(yaw_p) * dt_lag

        # 2. Windowed nearest waypoint (prevents jumping across adjacent parallel corridors)
        idx = self._find_nearest_idx(x_p, y_p)

        # 3. Curvature-adaptive Pure Pursuit lookahead (0.62m on hairpins .. 1.25m on straights)
        look_k = max(self.curv[(idx + k) % self.n_pts] for k in range(0, 18))
        base_ld = 0.90 + 0.20 * self.v_est
        lookahead = float(np.clip(base_ld / (1.0 + 0.45 * look_k), 0.62, 1.25))

        acc = 0.0
        tgt = idx
        for step in range(1, self.n_pts):
            nxt = (idx + step) % self.n_pts
            prev = (idx + step - 1) % self.n_pts
            acc += math.hypot(self.wx[nxt] - self.wx[prev], self.wy[nxt] - self.wy[prev])
            if acc >= lookahead:
                tgt = nxt
                break

        dx = self.wx[tgt] - x_p
        dy = self.wy[tgt] - y_p
        cy, sy = math.cos(yaw_p), math.sin(yaw_p)
        local_x = cy * dx + sy * dy
        local_y = -sy * dx + cy * dy

        ld2 = max(0.30, local_x * local_x + local_y * local_y)
        pp_angle = math.atan2(2.0 * self.wheelbase * local_y, ld2)

        # Pure Pursuit + quadratic LiDAR wall-guard + mild yaw-rate error damping
        yr_des = (self.v_est * math.tan(np.clip(pp_angle, -0.50, 0.50))) / self.wheelbase
        yr_err = self.yaw_rate - yr_des
        steer_ros = 0.95 * pp_angle + self.lidar_bias_left - 0.05 * yr_err
        steer_cmd = float(np.clip(steer_ros / self.max_steer, -0.95, 0.95))
        steer_cmd = 0.68 * steer_cmd + 0.32 * self.prev_steer
        self.prev_steer = steer_cmd

        # 4. Curvature-aware speed PID (looks 2.4m ahead to brake smoothly before hairpins)
        look_k_spd = max(self.curv[(idx + k) % self.n_pts] for k in range(0, 24))
        v_target = self.v_straight / (1.0 + 0.65 * look_k_spd + 0.35 * abs(steer_cmd))
        v_target = float(np.clip(v_target, self.v_min, self.v_straight))
        if self.min_front < 0.95:
            v_target = min(v_target, 0.65)

        v_err = v_target - self.v_est
        self.speed_int = float(np.clip(self.speed_int + v_err * 0.04, -0.3, 0.3))
        thr_cmd = 0.039 * v_target + 0.026 * v_err + 0.008 * self.speed_int
        # Keep min_thr > 0 (0.014) so AutoDRIVE CAWB doesn't slam full 428 N-m brake mid-corner!
        thr_cmd = float(np.clip(thr_cmd, 0.014, 0.064))
        thr_cmd = float(np.clip(thr_cmd, self.prev_thr - 0.014, self.prev_thr + 0.014))
        self.prev_thr = thr_cmd

        self.steer_pub.publish(Float32(data=steer_cmd))
        self.thr_pub.publish(Float32(data=thr_cmd))

        self._tick += 1
        if self._tick % 20 == 0:
            self.get_logger().info(
                f"idx={idx:3d} pos=({self.x:+.2f},{self.y:+.2f}) yaw={math.degrees(self.yaw):+.1f} "
                f"v={self.v_est:.2f}/{v_target:.2f} ld={lookahead:.2f} pp={math.degrees(pp_angle):+.1f} "
                f"L/R/F={self.d_left:.2f}/{self.d_right:.2f}/{self.min_front:.2f} "
                f"str={steer_cmd:+.2f} thr={thr_cmd:.3f} clr={self.min_clear_lap:.2f}m col={self.collisions} laps={self.lap_count}"
            )


def main():
    rclpy.init()
    node = AutoDrivePIDController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.steer_pub.publish(Float32(data=0.0))
            node.thr_pub.publish(Float32(data=0.0))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
