#!/usr/bin/env python3
"""
Reusable collision-checked periodic cubic B-spline smoother for any F1TENTH track.
Usage:
  python3 smooth_bspline.py --map maps/CustomTrack.yaml --raw waypoints/raw_path.csv \
    --out waypoints/smoothed_path.csv --plot waypoints/waypoints_preview.png
"""
import argparse
import csv
from pathlib import Path
import yaml
import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.interpolate import splprep, splev
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True, help="Occupancy grid .yaml path")
    ap.add_argument("--raw", required=True, help="Raw Dijkstra CSV (x, y)")
    ap.add_argument("--out", required=True, help="Output smoothed CSV")
    ap.add_argument("--plot", default="", help="Optional PNG plot path")
    ap.add_argument("--n-points", type=int, default=450)
    ap.add_argument("--min-clearance", type=float, default=0.24)
    args = ap.parse_args()

    map_yaml = Path(args.map)
    meta = yaml.safe_load(map_yaml.read_text())
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    img_path = map_yaml.parent / meta["image"]
    img = np.array(Image.open(img_path))
    H, W = img.shape
    x_max, y_max = ox + W * res, oy + H * res
    dist_m = ndimage.distance_transform_edt(img >= 200) * res

    def min_clr(xs, ys):
        cols = np.clip(np.round((xs - ox) / res).astype(int), 0, W - 1)
        rows = np.clip(np.round(H - 1 - (ys - oy) / res).astype(int), 0, H - 1)
        return float(dist_m[rows, cols].min())

    rx, ry = [], []
    with open(args.raw) as f:
        for row in csv.DictReader(f):
            rx.append(float(row["x"]))
            ry.append(float(row["y"]))
    rx, ry = np.array(rx), np.array(ry)

    ds = np.hypot(np.diff(rx), np.diff(ry))
    s_cum = np.concatenate([[0.0], np.cumsum(ds)])
    n_ctrl = max(45, int(s_cum[-1] / 0.35))
    s_ctrl = np.linspace(0.0, s_cum[-1], n_ctrl, endpoint=False)
    cx = np.append(np.interp(s_ctrl, s_cum, rx), np.interp(0.0, s_cum, rx))
    cy = np.append(np.interp(s_ctrl, s_cum, ry), np.interp(0.0, s_cum, ry))

    best = None
    for s_val in [10.0, 6.0, 4.0, 2.5, 1.5, 0.8, 0.4, 0.2, 0.1]:
        tck, _ = splprep([cx, cy], s=s_val, per=True, k=3)
        u = np.linspace(0.0, 1.0, args.n_points, endpoint=False)
        sx, sy = np.array(splev(u, tck))
        clr = min_clr(sx, sy)
        if clr >= args.min_clearance:
            best = (s_val, clr, sx, sy)
            break
    if best is None:
        tck, _ = splprep([cx, cy], s=0.05, per=True, k=3)
        u = np.linspace(0.0, 1.0, args.n_points, endpoint=False)
        sx, sy = np.array(splev(u, tck))
        best = (0.05, min_clr(sx, sy), sx, sy)

    s_val, clr, sx, sy = best
    dx = np.roll(sx, -1) - np.roll(sx, 1)
    dy = np.roll(sy, -1) - np.roll(sy, 1)
    yaw = np.arctan2(dy, dx)

    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    with out_p.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["index", "x", "y", "yaw_rad"])
        for i in range(len(sx)):
            w.writerow([i, f"{sx[i]:.6f}", f"{sy[i]:.6f}", f"{yaw[i]:.6f}"])

    if args.plot:
        fig, ax = plt.subplots(figsize=(8, 11), dpi=150)
        ax.imshow(img, cmap="gray", extent=[ox, x_max, oy, y_max], origin="upper")
        ax.plot(rx, ry, color="#f97316", lw=1.0, alpha=0.45, label=f"Raw Dijkstra ({len(rx)} pts)")
        ax.plot(np.append(sx, sx[0]), np.append(sy, sy[0]), color="#22c55e", lw=2.5, label=f"Periodic B-Spline ({len(sx)} pts, min_clr={clr:.2f}m)")
        ax.scatter([sx[0]], [sy[0]], color="#ef4444", s=130, zorder=5, label="Start / Spawn")
        ax.set_title("Global Waypoints & Periodic Cubic B-Spline Smoothing", fontweight="bold")
        ax.set_xlabel("X_ros (m)"); ax.set_ylabel("Y_ros (m)")
        ax.legend(loc="lower right"); ax.grid(True, alpha=0.25)
        plt.tight_layout()
        plt.savefig(args.plot)

    print(f"Smoothed {len(sx)} pts (s={s_val}, min_clearance={clr:.3f}m) -> {out_p}")


if __name__ == "__main__":
    main()
