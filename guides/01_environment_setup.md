# Guide 01 — Ground-Zero Environment & Software Setup

Start here on a brand-new Windows 10/11 PC with nothing installed.

---

## 1. Install WSL2 & Ubuntu 22.04

Open **Windows PowerShell as Administrator** and run:
```powershell
wsl --install -d Ubuntu-22.04
```
1. Reboot Windows when prompted.
2. Launch **Ubuntu 22.04** from the Start Menu and create your Linux username and password.

---

## 2. Install Unity Hub & Unity `2022.3.52f1` (Windows)

1. Download and install **Unity Hub** from https://unity.com/download.
2. Sign in and activate a free **Unity Personal** license.
3. Go to **Installs → Install Editor** and install **Unity `2022.3.52f1` (LTS)** (use the Unity Download Archive if it is not shown on the main list).
4. Select modules:
   - **Windows Build Support (Mono)** *(included by default)*
   - **Linux Build Support (Mono)** *(optional — only if you want `.x86_64` builds)*

> **Note:** If you later add an editor via **Locate** and need Linux Build Support (Mono), run Unity's standalone module installer for `2022.3.52f1` (`1120fcb54228`) and point it to your `2022.3.52f1` Editor folder.

---

## 3. Download AutoDRIVE Unity Source & Custom `.fbx` Maps (Windows)

1. **AutoDRIVE Simulator Unity Project** — **important:** the Unity project lives on the `AutoDRIVE-Simulator` branch (the default `AutoDRIVE` branch only contains README/images):
   ```powershell
   # Using WSL git (no Windows Git install needed):
   wsl git clone -b AutoDRIVE-Simulator https://github.com/Tinker-Twins/AutoDRIVE.git /mnt/e/AutoDRIVE
   ```
   *(If you already cloned the default branch into `E:\AutoDRIVE`, just switch branches with `wsl git -C /mnt/e/AutoDRIVE checkout AutoDRIVE-Simulator`.)*
2. **Official F1TENTH Custom Maps (`.fbx`):**
   ```powershell
   git clone https://github.com/shirleyesquibel53/autodrive-custom-maps.git E:\autodrive-custom-maps
   ```
3. **Register in Unity Hub:**
   - Open **Unity Hub → Projects → Add → Add project from disk** → choose `E:\AutoDRIVE`.
   - Set Editor Version to **`2022.3.52f1`** and click to open.
   - Wait for the first-time asset import to complete (10–20 minutes on the first open).

---

## 4. Install ROS 2 Humble & Python Dependencies (WSL2 Ubuntu 22.04)

Open **Ubuntu 22.04 (WSL)** and run:
```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release git git-lfs
sudo locale-gen en_US en_US.UTF-8

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
  sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update && sudo apt install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-venv python3-tk \
  python3-scipy python3-matplotlib python3-pil \
  ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager \
  ros-humble-slam-toolbox \
  ros-humble-tf2-ros \
  ros-humble-rviz2 \
  ros-humble-rosbag2
```

Verify ROS 2 works:
```bash
source /opt/ros/humble/setup.bash
ros2 --help
```

---

## 5. Build the AutoDRIVE ROS 2 Bridge (`~/autodrive_ws`)

The bridge connects Windows AutoDRIVE Simulator (Socket.IO on TCP port `4567`) to ROS 2 topics in WSL2:
```bash
mkdir -p ~/autodrive_ws/src && cd ~/autodrive_ws/src
git clone -b AutoDRIVE-Devkit --depth 1 https://github.com/Tinker-Twins/AutoDRIVE.git AutoDRIVE-Devkit
mv "AutoDRIVE-Devkit/ADSS Toolkit/autodrive_ros2/autodrive_f1tenth" ./autodrive_f1tenth
rm -rf AutoDRIVE-Devkit
cd ~/autodrive_ws

# Create an isolated Python virtualenv for Socket.IO / gevent dependencies
python3 -m venv venv
source venv/bin/activate
pip install "python-socketio==4.6.1" "python-engineio==3.13.2" "Flask==2.2.5" "Werkzeug==2.2.3" eventlet gevent gevent-websocket attrdict3 pillow
deactivate

# Build the ROS 2 bridge workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

---

## 6. Build the Planner & TF Broadcaster Workspace (`~/f1tenth_ws`)

```bash
mkdir -p ~/f1tenth_ws/src && cd ~/f1tenth_ws/src
git clone https://github.com/shirleyesquibel53/f1tenth_pid_controller.git
# Also place your f1tenth_global_planner package (providing global_planner_node & sim_tf_broadcaster_node) in ~/f1tenth_ws/src
cd ~/f1tenth_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

---

Next: **[Guide 02 — Spawning & Building a New Map in Unity](02_unity_new_map_setup.md)**
