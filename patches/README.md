# Patches for `f1tenth_gym_ros`

This repo doesn't vendor the official [f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros) simulator (it's third-party code with its own license/history). Clone it yourself into `src/f1tenth_gym_ros`, then apply this patch before building:

```bash
cd src/f1tenth_gym_ros
git apply ../../patches/f1tenth_gym_ros.patch
```

## What this patch does

- **`Dockerfile`**: adds `ros-foxy-slam-toolbox` to the image so `slam_toolbox` doesn't need to be installed live in a running container.
- **`docker-compose.yml`**: mounts the whole `src/` directory (not just the simulator's own repo) into the container, so custom packages (`wall_follow`, `follow_the_gap`, `pure_pursuit`, etc.) are visible and buildable alongside the simulator.
- **`f1tenth_gym_ros/gym_bridge.py`**: two real bugs that block SLAM from ever integrating a single scan into a map (see `milestone2/README.md` and `REPORT.md` for the full diagnosis):
  1. `/tf` was published *after* `/scan` despite sharing the same timestamp, causing `slam_toolbox`'s transform lookups to fail almost every time (`ExtrapolationException`). Fixed by publishing tf first.
  2. `angle_increment` was computed as `scan_fov / scan_beams` instead of `scan_fov / (scan_beams - 1)`, an off-by-one that made `angle_max` not actually match the last range reading — `slam_toolbox`'s scan-matching backend silently rejected every scan because of the resulting size mismatch.
- **`launch/gym_bridge.rviz`**: adds a second "SLAM Map" display panel subscribed to `/slam/map`, since the default config only shows the static ground-truth `/map` and has no way to visualize a live-built SLAM map.
