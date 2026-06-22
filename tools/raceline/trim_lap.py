#!/usr/bin/env python3
"""Trim the raw recorded lap down to exactly one closed loop.

The recording started right at the car's spawn point and was stopped a
little after the car visually completed a lap, so it likely runs a bit
past the true loop-closure point. We find the first time (after some
minimum distance traveled, so we don't trivially match the start itself)
that the path comes back close to the starting point, and cut there.
"""
import csv
import numpy as np

MAP_DIR = "/home/attiahimself/f1tenth_ws/src/slam_config"
CLOSE_THRESHOLD_M = 0.3
MIN_TRAVEL_BEFORE_CHECK_M = 20.0  # ignore the start itself / first few meters


def main():
    rows = []
    with open(f"{MAP_DIR}/recorded_lap_raw.csv") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append((float(r["t"]), float(r["x"]), float(r["y"]), float(r["yaw"]), float(r["speed"])))

    t = np.array([r[0] for r in rows])
    x = np.array([r[1] for r in rows])
    y = np.array([r[2] for r in rows])
    yaw = np.array([r[3] for r in rows])
    speed = np.array([r[4] for r in rows])

    seg_len = np.hypot(np.diff(x), np.diff(y))
    cum_len = np.concatenate([[0.0], np.cumsum(seg_len)])
    print(f"Total recorded path length: {cum_len[-1]:.1f} m over {t[-1]-t[0]:.1f} s "
          f"(avg speed {cum_len[-1]/(t[-1]-t[0]):.2f} m/s)")

    x0, y0 = x[0], y[0]
    dist_to_start = np.hypot(x - x0, y - y0)

    candidates = np.where((cum_len > MIN_TRAVEL_BEFORE_CHECK_M) & (dist_to_start < CLOSE_THRESHOLD_M))[0]
    if len(candidates) == 0:
        print("No loop closure found — car never returned near the start point. "
              "Try increasing CLOSE_THRESHOLD_M.")
        return
    end_idx = candidates[0]
    print(f"Loop closure at index {end_idx}/{len(rows)-1}, "
          f"t={t[end_idx]-t[0]:.1f}s, path length={cum_len[end_idx]:.1f}m, "
          f"dist_to_start={dist_to_start[end_idx]:.2f}m")

    x_trim = x[:end_idx + 1].copy()
    y_trim = y[:end_idx + 1].copy()
    yaw_trim = yaw[:end_idx + 1].copy()
    speed_trim = speed[:end_idx + 1].copy()
    # Close the loop exactly
    x_trim[-1], y_trim[-1] = x0, y0

    with open(f"{MAP_DIR}/centerline_trimmed.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y", "yaw", "speed"])
        writer.writerows(zip(x_trim, y_trim, yaw_trim, speed_trim))
    print(f"Saved {len(x_trim)} trimmed closed-loop points to {MAP_DIR}/centerline_trimmed.csv")

    import yaml
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image

    with open(f"{MAP_DIR}/levine_slam_map.yaml") as f:
        meta = yaml.safe_load(f)
    img = np.array(Image.open(f"{MAP_DIR}/levine_slam_map.pgm"))
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]
    height = img.shape[0]
    cols = (x_trim - ox) / res
    prows = height - 1 - (y_trim - oy) / res

    plt.figure(figsize=(10, 10))
    plt.imshow(img, cmap="gray", origin="upper")
    plt.plot(cols, prows, "r-", linewidth=1.5)
    plt.scatter([cols[0]], [prows[0]], c="lime", s=60, zorder=5, label="start/end")
    plt.legend()
    plt.title("Trimmed single-loop racing line over SLAM map")
    plt.savefig(f"{MAP_DIR}/centerline_trimmed_debug.png", dpi=150)
    print(f"Saved debug overlay to {MAP_DIR}/centerline_trimmed_debug.png")


if __name__ == "__main__":
    main()
