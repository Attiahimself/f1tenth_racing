#!/usr/bin/env python3
"""Turn the trimmed single-loop path into a racing line with a curvature-based
speed profile: fast on straights, slower in tight turns, instead of the flat
constant speed used for the wall-following recording.

Steps: resample the path to uniform arc-length spacing (the raw recording is
very dense — ~250Hz — and noisy at that resolution for curvature estimates),
fit a periodic cubic spline through it (per=1 guarantees the curve closes
smoothly with no heading kink at the start/end seam — a plain moving-average
smoother still left a small kink there since it doesn't enforce periodicity),
compute curvature analytically from the spline's derivatives, derive a target
speed from a max-lateral-accel limit (v <= sqrt(a_lat_max / kappa)), then run
a forward/backward acceleration-limited pass (twice around, since the path
is a closed loop) so the speed can't jump faster than the car could actually
accelerate.
"""
import csv
import numpy as np
import yaml
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image
from scipy.interpolate import splprep, splev

MAP_DIR = "/home/attiahimself/f1tenth_ws/src/slam_config"
DS = 0.05          # resample spacing, m
SPLINE_SMOOTHING = 2.5  # splprep `s` — higher = smoother/less faithful to raw path
A_LAT_MAX = 6.0    # max lateral accel, m/s^2 — tune this for "faster"/"safer"
A_LONG_MAX = 3.0   # max accel/decel along the path, m/s^2
V_MIN = 1.5
V_MAX = 5.0


def main():
    xs, ys = [], []
    with open(f"{MAP_DIR}/centerline_trimmed.csv") as f:
        reader = csv.DictReader(f)
        for r in reader:
            xs.append(float(r["x"]))
            ys.append(float(r["y"]))
    xs, ys = np.array(xs), np.array(ys)

    seg = np.hypot(np.diff(xs), np.diff(ys))
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total_len = cum[-1]
    n_samples = int(total_len / DS)
    s_uniform = np.linspace(0, total_len, n_samples, endpoint=False)
    x_u = np.interp(s_uniform, cum, xs)
    y_u = np.interp(s_uniform, cum, ys)

    # Periodic spline fit: per=1 forces matching position+derivatives at the
    # seam, so there's no kink where the recorded lap closes on itself.
    tck, _ = splprep([x_u, y_u], per=1, s=SPLINE_SMOOTHING)
    u_fine = np.linspace(0, 1, n_samples, endpoint=False)
    x_s, y_s = splev(u_fine, tck)
    x_s, y_s = np.array(x_s), np.array(y_s)

    dx, dy = splev(u_fine, tck, der=1)
    ddx, ddy = splev(u_fine, tck, der=2)
    dx, dy, ddx, ddy = np.array(dx), np.array(dy), np.array(ddx), np.array(ddy)
    speed_param = np.hypot(dx, dy)
    kappa = np.abs(dx * ddy - dy * ddx) / np.maximum(speed_param ** 3, 1e-9)

    n = len(x_s)
    v_curve = np.sqrt(A_LAT_MAX / np.maximum(kappa, 1e-6))
    v_curve = np.clip(v_curve, V_MIN, V_MAX)

    # Forward/backward acceleration-limited pass, twice around since closed loop
    v = v_curve.copy()
    ds_arr = np.full(n, DS)
    for _ in range(2):
        for i in range(1, n + 1):
            j, jm1 = i % n, (i - 1) % n
            v[j] = min(v[j], np.sqrt(v[jm1] ** 2 + 2 * A_LONG_MAX * ds_arr[jm1]))
        for i in range(n, 0, -1):
            j, jp1 = i % n, (i + 1) % n
            v[j] = min(v[j], np.sqrt(v[jp1] ** 2 + 2 * A_LONG_MAX * ds_arr[j]))

    with open(f"{MAP_DIR}/raceline_final.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y", "v"])
        writer.writerows(zip(x_s, y_s, v))
    print(f"Saved {n} points to {MAP_DIR}/raceline_final.csv")
    print(f"Speed range: {v.min():.2f} - {v.max():.2f} m/s, mean {v.mean():.2f} m/s")
    print(f"Loop length: {total_len:.1f} m, est. lap time: {np.sum(ds_arr / v):.1f} s "
          f"(was {total_len/1.29:.1f}s at recorded avg 1.29 m/s)")

    with open(f"{MAP_DIR}/levine_slam_map.yaml") as f:
        meta = yaml.safe_load(f)
    img = np.array(Image.open(f"{MAP_DIR}/levine_slam_map.pgm"))
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]
    height = img.shape[0]
    cols = (x_s - ox) / res
    prows = height - 1 - (y_s - oy) / res

    plt.figure(figsize=(10, 10))
    plt.imshow(img, cmap="gray", origin="upper")
    sc = plt.scatter(cols, prows, c=v, cmap="RdYlGn", s=6, vmin=V_MIN, vmax=V_MAX)
    plt.colorbar(sc, label="target speed (m/s)")
    plt.title("Racing line with curvature-based speed profile")
    plt.savefig(f"{MAP_DIR}/raceline_final_debug.png", dpi=150)
    print(f"Saved debug overlay to {MAP_DIR}/raceline_final_debug.png")


if __name__ == "__main__":
    main()
