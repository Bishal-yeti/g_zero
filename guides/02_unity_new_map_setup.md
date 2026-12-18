# Guide 02 — Spawning, Editing & Building a New Map in Unity

This guide takes any `.fbx` track (e.g., `Track1_F1Tenth.fbx` – `Track5_F1Tenth.fbx`) and turns it into a standalone AutoDRIVE Simulator executable that **loads your map automatically on startup** (so nobody else needs Unity installed to run it).

---

## 1. Import Your `.fbx` Track into Unity

1. Open `E:\AutoDRIVE` in Unity `2022.3.52f1`.
2. In the **Project** panel, right-click `Assets` → **Create → Folder** → name it `CustomTrack`.
3. Drag your `TrackX_F1Tenth.fbx` (and any `.mat` material files) into `Assets/CustomTrack/`.

---

## 2. Create a Clean Scene From `F1TENTH.unity`

1. Double-click `Assets/Scenes/F1TENTH.unity` to open the base F1TENTH scene.
2. Immediately click **File → Save As…** and save as `Assets/Scenes/F1TENTH_CustomTrack.unity`.
3. In the **Hierarchy** (left panel), delete the existing **`Infrastructure`** GameObject (removes the default track and any missing prefabs).

---

## 3. Spawn the New Track & Enable Physics + LiDAR Colliders

1. Drag `Assets/CustomTrack/TrackX_F1Tenth.fbx` from the Project panel into the **Hierarchy**.
2. Select it and set its **Transform** in the Inspector:
   - Position: `(0, 0, 0)`
   - Rotation: `(0, 0, 0)`
   - Scale: `(1, 1, 1)`
3. Expand the track object in the Hierarchy and select its barrier collider mesh (typically named `Barreras_Collider` or `Walls_Collider`):
   - Set **Layer** (top-right of Inspector) to **`Default` (0)** — both car wheels and the AutoDRIVE LiDAR raycaster require layer `0`.
   - Click **Add Component → Mesh Collider** and assign the object's `MeshFilter.sharedMesh`.
   - Uncheck its **Mesh Renderer** if there is a separate visual barrier mesh (e.g., `Barreras_Tubo`).

---

## 4. Close Any Unwanted Gaps / Shortcuts (Optional)

If your track has open gaps in the inner island that you want to seal:
- **Manual method:** Right-click Hierarchy → **3D Object → Cube**, position/rotate/scale (`W`/`E`/`R`) across the gap, verify **Layer = `Default`** and **Box Collider** (`Is Trigger` unchecked), and drag the yellow tube material onto it.
- **Smooth curved method:** Use `templates/BuildCustomTrackScene.cs` (copy into `Assets/Editor/`), which builds flush multi-segment cubic Bézier walls copying the exact `layer`, `tag`, `PhysicMaterial`, and visual `Material` from `Barreras_Collider` / `Barreras_Tubo`.

---

## 5. Position the Car Spawn (`F1TENTH`) & Check Car Physics

1. Select **`F1TENTH`** in the Hierarchy.
2. Place it centered on top of the start/chequered flag (`Linea_Meta`) at `Y = 0.08`, rotated in `Y` so the front of the car faces cleanly down the opening straight.
3. **Important Physics Rule:**
   - Keep `F1TENTH`'s `Rigidbody → Constraints` set to **`None`** (freezing X/Z rotation on a `WheelCollider` vehicle conflicts with Unity PhysX suspension and causes the car to bounce/fly on corners).
   - Keep `WheelCollider` friction stiffness mild (`sideways ≈ 1.0–1.15`, `forward ≈ 0.8–0.90`).

---

## 6. Frame the Full Track in `Trackcam`

1. In the Hierarchy, locate **`Trackcam`** *(note: it is **inactive** in Edit Mode until Play Mode switches to it)*.
2. Set its Rotation to `(90, yaw, 0)` (pointing straight down).
3. Center its `(X, Z)` over the middle of the track and increase its `Y` height (or `Orthographic Size`) until the entire track fits inside the camera preview with ~20–30% margin so nothing is cut off by the left HUD sidebar.

---

## 7. Build Standalone Executable (Loads Your Map on Startup!)

1. Press **`Ctrl + S`** to save `F1TENTH_CustomTrack.unity`.
2. Close any running `AutoDRIVE Simulator.exe` so Windows does not lock the output file.
3. Open **File → Build Settings…**:
   - Click **Add Open Scenes**.
   - **Uncheck every other scene** so `F1TENTH_CustomTrack.unity` is at index **`0`** — this guarantees your new map loads automatically on startup.
   - Click **Player Settings → Other Settings** and verify **Scripting Backend = Mono**.
4. Click **Build** and choose an output folder (e.g., `E:\AutoDRIVE_CustomTrack_Windows\`).
   - *(Or use `AutoDRIVE → Build Current Scene (Windows)` from `templates/BuildCustomTrackScene.cs`, which never resets your manual scene edits.)*

### Test Launch (Windows PowerShell)
```powershell
& "E:\AutoDRIVE_CustomTrack_Windows\AutoDRIVE Simulator.exe" -force-d3d11 -screen-fullscreen 0 -screen-width 1280 -screen-height 720
```
- `-force-d3d11` prevents Direct3D 12 crashes on older NVIDIA GPUs (e.g., GT 730).
- `-screen-fullscreen 0 -screen-width 1280 -screen-height 720` opens in a clean resizable window.

---

Next: **[Guide 03 — Mapping, Global Path Planning & Smoothing](03_mapping_and_waypoints.md)**
