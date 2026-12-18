# Guide 05 — Troubleshooting & Publishing to GitHub

---

## 1. Proven Fixes for Every Common Issue

| Symptom | Root Cause | Exact Fix |
| :--- | :--- | :--- |
| `AutoDRIVE Simulator.exe` crashes immediately on launch | Direct3D 12 crashes on older NVIDIA GPUs (e.g., GT 730) | Always launch with `-force-d3d11` |
| `Fatal error: Unable to load mono library ... mono-2.0-bdwgc.dll` | Missing `MonoBleedingEdge` folder in build directory | Copy `MonoBleedingEdge` from `Unity\2022.3.52f1\Editor\Data\PlaybackEngines\windowsstandalonesupport\Variations\win64_player_nondevelopment_mono\` into your build folder |
| Manual Unity edits disappear after clicking a custom Build menu | Build script reopened base `F1TENTH.unity` and overwrote scene | Save scene (`Ctrl + S`) and use **File → Build Settings → Build** (or `AutoDRIVE → Build Current Scene`) |
| `Trackcam` not found by Editor script | `Trackcam` is **inactive** in Edit Mode (`GameObject.Find` ignores inactive objects) | Use `Resources.FindObjectsOfTypeAll<Camera>()` filtered by `cam.gameObject.scene.IsValid()` |
| Car bounces or flies on corners in Unity | Freezing `Rigidbody` X/Z rotation conflicts with Unity `WheelCollider` solver, or stiffness too high (`> 2.0`) | Set `Rigidbody.constraints = None` and keep `WheelCollider` stiffness mild (`1.0–1.15`) |
| `OSError: [Errno 98] Address already in use: ('', 4567)` | Stale `autodrive_incoming_bridge` process holding port `4567` | Run `fuser -k 4567/tcp` before starting the bridge |
| `No transform map -> f1tenth_1` | `sim_tf_broadcaster_node` is not running or AutoDRIVE needs reconnect | Run `ros2 run f1tenth_global_planner sim_tf_broadcaster_node` and toggle **Disconnect → Connect** in AutoDRIVE |
| Car steers straight into walls or spins out randomly | Inverted `steering_sign`, `thr > 0.12` (rockets to `4 m/s`), or `QoS depth=20` 3–5 s message lag | Use `templates/autodrive_pid_controller.py` (`+steer = LEFT`, `KEEP_LAST depth=1`, `thr ∈ [0.026, 0.062]`, `0.14 s` lead prediction) |
| `Node not found` on `ros2 lifecycle set /map_server` | Fixed `sleep 2` ran before `map_server` finished registering | Use `until ros2 node list 2>/dev/null \| grep -q "/map_server"; do sleep 0.5; done` |
| `frame 'lidar' earlier than transform cache` in RViz2 replay | Missing static transform from `f1tenth_1` to `lidar` | Run `ros2 run tf2_ros static_transform_publisher 0 0 0.1 0 0 0 f1tenth_1 lidar &` |

---

## 2. Publishing Your Project to GitHub (With Ready-to-Run Release)

### Step 1 — Configure Git LFS for Large Files (`.fbx`, `.mp4`, `.db3`)
```bash
git init -b main
git lfs install
git lfs track "*.fbx" "*.mp4" "*.db3" "*.mcap" "*.bag"
git add .gitattributes
```

### Step 2 — Push Your Repository
```bash
git add -A
git commit -m "Complete AutoDRIVE F1TENTH custom track pipeline"
git remote add origin https://github.com/<USERNAME>/<REPO_NAME>.git
git push -u origin main
```

### Step 3 — Upload Your Pre-Built Simulator as a GitHub Release (No Unity Needed for Others!)
Zip your built Windows simulator folder (excluding `*_BurstDebugInformation_*`) in PowerShell:
```powershell
$src = "E:\AutoDRIVE_CustomTrack_Windows"
$stage = "E:\ReleaseStage\AutoDRIVE_CustomTrack_Windows"
New-Item -ItemType Directory -Path $stage -Force | Out-Null
Get-ChildItem $src | Where-Object { $_.Name -notlike "*BurstDebugInformation*" } | Copy-Item -Destination $stage -Recurse -Force
Compress-Archive -Path $stage -DestinationPath "E:\AutoDRIVE_CustomTrack_Windows.zip" -CompressionLevel Optimal
```
Upload to GitHub Releases from WSL (supports up to 2 GB per file):
```bash
gh release create v1.0-simulator /mnt/e/AutoDRIVE_CustomTrack_Windows.zip \
  --repo <USERNAME>/<REPO_NAME> \
  --title "AutoDRIVE Simulator — Custom Track (Ready-to-Run)" \
  --notes "Unzip and run AutoDRIVE Simulator.exe -force-d3d11. Custom track loads automatically on startup."
```

### Step 4 — Embed Videos in `README.md`
- **YouTube links:** Use a clickable `hqdefault.jpg` thumbnail (`[![Watch on YouTube](https://img.youtube.com/vi/<VIDEO_ID>/hqdefault.jpg)](https://youtu.be/<VIDEO_ID>)`).
- **Auto-playing inline preview on GitHub:** Convert a 10-second clip to a lightweight GIF (`ffmpeg -ss 5 -t 10 -i video.mp4 -vf "fps=8,scale=840:-1" preview.gif`) and wrap it in your YouTube link!
