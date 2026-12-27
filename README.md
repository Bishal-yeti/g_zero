# AutoDRIVE F1TENTH — Ground-Zero Complete Guide (`g_zero`)

A complete, sorted, **ground-zero handbook and starter toolkit** for building an autonomous F1TENTH racing stack on **any custom track (`.fbx`)** in **AutoDRIVE Simulator** (Windows + WSL2 Ubuntu 22.04 / Linux) with **ROS 2 Humble** — starting from a brand-new PC with nothing installed.

---

## Step-by-Step Roadmap

Follow the numbered guides in exact order:

| Stage | Guide | What You Will Complete |
| :---: | :--- | :--- |
| **1** | [01 — Environment & Software Setup](guides/01_environment_setup.md) | Install WSL2 (Ubuntu 22.04), ROS 2 Humble, AutoDRIVE ROS 2 Bridge, Planner/Controller workspaces, Unity Hub, Unity `2022.3.52f1`, AutoDRIVE Unity source, and custom `.fbx` tracks. |
| **2** | [02 — Spawning & Building a New Map in Unity](guides/02_unity_new_map_setup.md) | Import any `.fbx` map, set up `Default`-layer `MeshCollider`s, close gaps/shortcuts, place `F1TENTH` on the chequered flag, frame `Trackcam`, verify car physics, and build standalone Windows (`.exe`) & Linux (`.x86_64`) executables. |
| **3** | [03 — Mapping, Global Path Planning & Smoothing](guides/03_mapping_and_waypoints.md) | Generate a 2D occupancy grid (`.pgm`/`.yaml`) via direct IPS-aligned `.fbx` rasterization or live `slam_toolbox`, plan a centered full-loop path with Dijkstra, and smooth it with a collision-verified periodic cubic B-spline. |
| **4** | [04 — Controller, Speed Tuning, 10-Lap Run & Rosbags](guides/04_controller_and_execution.md) | Configure the zero-lag controller (full math & parameter reference), adjust vehicle speed, run 10 collision-free laps with live telemetry, and record & replay ROS 2 bags in RViz2. |
| **5** | [05 — Troubleshooting & Publishing to GitHub](guides/05_troubleshooting_and_github.md) | Proven fixes for every common issue (D3D11 crash, `MonoBleedingEdge`, `steering_sign`, `depth=1` QoS lag, `map_server` lifecycle wait) plus Git LFS & GitHub Release packaging. |
| **6** | [06 — Editing & Tuning the PID Controller](guides/06_pid_controller_editing_and_tuning.md) | Complete hands-on procedure for adapting & tuning the PID / Pure Pursuit controller on any new track: pre-flight checks, bridge freeze patches, every parameter explained, and a symptom-to-fix cheatsheet. |

---

## Repository Layout

```text
g_zero/
├── README.md                                 # Master roadmap (you are here)
├── guides/
│   ├── 01_environment_setup.md               # Ground-zero OS, ROS 2, Unity Hub & repo setup
│   ├── 02_unity_new_map_setup.md             # Spawning, editing & building any new .fbx map
│   ├── 03_mapping_and_waypoints.md           # SLAM / IPS map, Dijkstra & periodic B-spline
│   ├── 04_controller_and_execution.md        # Controller math, speed tuning, 10-lap run & rosbags
│   ├── 05_troubleshooting_and_github.md      # All known pitfalls solved + GitHub Release guide
│   └── 06_pid_controller_editing_and_tuning.md # Deep-dive PID editing, bridge patches & tuning cheatsheet
└── templates/
    ├── autodrive_pid_controller.py           # Zero-lag Pure Pursuit + PID + LiDAR Wall-Guard controller
    ├── live_telemetry_gui.py                 # Standalone Tkinter live telemetry & lap-time GUI
    ├── BuildCustomTrackScene.cs              # Unity Editor menu automation template
    ├── smooth_bspline.py                     # Collision-checked periodic cubic B-spline smoother
    └── replay_rosbag.sh                      # One-command ROS 2 bag + RViz2 replay script
```

---

## End-to-End Pipeline Overview

```mermaid
flowchart LR
    A["1. PC Setup\nWSL2 + ROS 2 Humble\n+ Unity 2022.3.52f1"] --> B["2. Unity Custom Map\nImport .fbx + Colliders\n+ Spawn + Trackcam\n+ Build .exe"]
    B --> C["3. 2D Map\nIPS-Aligned .pgm/.yaml\nor Live SLAM"]
    C --> D["4. Global Planning\nWalled Map + Dijkstra\n+ Periodic B-Spline"]
    D --> E["5. Autonomous Control\nPure Pursuit + PID\n+ LiDAR Wall-Guard\n(10 Clean Laps)"]
    E --> F["6. Verification\nLive Telemetry GUI\n+ ROS 2 Bag Replay\n+ GitHub Release"]
```

---

## Quick Checklist Before You Start
- [ ] Windows 10/11 (64-bit) with virtualization enabled for WSL2
- [ ] ~25 GB free disk space (for WSL2 Ubuntu + ROS 2 Humble + Unity `2022.3.52f1` + AutoDRIVE project)
- [ ] Your assigned track `.fbx` file (e.g., `Track1_F1Tenth.fbx` – `Track5_F1Tenth.fbx`)

Start with **[Guide 01 — Environment & Software Setup](guides/01_environment_setup.md)**!
