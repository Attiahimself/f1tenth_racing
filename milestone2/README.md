# Milestone 2 — Sensor Integration and Navigation

F1Tenth (RoboRacer) competition project. This folder contains everything for Milestone 2: reactive obstacle avoidance, SLAM mapping of the Levine loop, a recorded-and-optimized racing line, Pure Pursuit path tracking, and real (non-ground-truth) localization against the saved map.

## Contents

- [`../src/follow_the_gap/`](../src/follow_the_gap/) — reactive obstacle avoidance (`follow_the_gap_node`) and the corridor-centering + gap-avoidance merge actually used to drive (`reactive_nav_node`).
- [`../src/raceline_recorder/`](../src/raceline_recorder/) — records a driven lap's odometry to a CSV (used to build the racing line).
- [`../src/pure_pursuit/`](../src/pure_pursuit/) — Pure Pursuit path tracking along the final racing line, driven off `slam_toolbox`'s real localized pose (via `tf2`, not ground-truth odometry).
- [`../src/slam_config/`](../src/slam_config/) — `slam_toolbox` params (mapping + localization modes), the saved map (`levine_slam_map.pgm`/`.yaml`), the final racing line (`raceline_final.csv`), and debug visualizations.
- [`../tools/raceline/`](../tools/raceline/) — offline scripts that turn a recorded lap into the final racing line (`trim_lap.py`, `build_speed_profile.py`).
- `REPORT.md` — the milestone report (goals, approach, challenges, results) — not tracked in this repo, kept locally.

A much more detailed, beginner-friendly write-up (SLAM concepts, Pure Pursuit derivation, full code walkthrough, debugging journey, anticipated exam questions) is kept locally, not in this repo.

## How to run

All commands run inside the sim container (`docker exec -it f1tenth_gym_ros-sim-1 bash`, then `source /opt/ros/foxy/setup.bash && source /sim_ws/install/local_setup.bash`), after `docker compose up -d` and launching `ros2 launch f1tenth_gym_ros gym_bridge_launch.py` as in Milestone 1.

### 1. Reactive navigation only (no map needed)

```bash
ros2 run follow_the_gap reactive_nav_node
```

### 2. Build your own map with SLAM

```bash
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file /sim_ws/src/slam_config/slam_params.yaml \
  -r /map:=/slam/map -r /map_updates:=/slam/map_updates
ros2 run follow_the_gap reactive_nav_node   # or wall_follow_node, to drive the lap
# after a full loop:
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/sim_ws/src/slam_config/<name>'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/sim_ws/src/slam_config/<name>_serialized'}"
```
`save_map` gives a `.pgm`/`.yaml` raster (for viewing / map_server). `serialize_map` gives the `.posegraph`/`.data` pose-graph that **localization mode requires** — `save_map` alone is not enough to later localize.

### 3. Localize against the saved map

```bash
ros2 run slam_toolbox localization_slam_toolbox_node --ros-args --params-file /sim_ws/src/slam_config/slam_params_localization.yaml \
  -r /map:=/slam/map -r /map_updates:=/slam/map_updates
```

### 4. Drive the optimized racing line with Pure Pursuit (using the real localized pose)

```bash
ros2 run pure_pursuit pure_pursuit_node --ros-args -p lookahead:=1.2
```
Requires step 3 to be running first — `pure_pursuit_node` waits for the `slam_map`->`map` transform (logging "Waiting for..." until it appears) before it starts driving, since it converts the racing line's waypoints into the localized `slam_map` frame at startup, then drives off a live `slam_map`->`ego_racecar/base_link` lookup every control tick instead of subscribing to `/ego_racecar/odom`.

### Regenerating the racing line from a fresh recording

```bash
ros2 run raceline_recorder lap_recorder_node   # Ctrl+C after one lap, saves recorded_lap_raw.csv
python3 ../tools/raceline/trim_lap.py             # -> centerline_trimmed.csv
python3 ../tools/raceline/build_speed_profile.py  # -> raceline_final.csv (what pure_pursuit_node loads)
```
The offline scripts need `numpy`, `scipy`, `matplotlib`, `pyyaml` — none of which are on the host by default (Ubuntu 24.04 blocks bare `pip install`). Use a venv: `python3 -m venv tools_venv && tools_venv/bin/pip install numpy scipy matplotlib pyyaml` (not tracked in this repo, regenerate locally).

## Tunable parameters

`pure_pursuit_node` (override with `--ros-args -p name:=value`):

| Parameter | Default | Meaning |
|---|---|---|
| `lookahead` | `1.2` | Distance ahead (m) the controller targets on the racing line |
| `speed_scale` | `1.0` | Multiplier on each waypoint's stored speed |
| `max_speed` | `5.0` | Speed clamp, m/s |
| `max_steering_angle` | `0.4189` | Steering clamp, radians (~24°) |
| `control_rate_hz` | `50.0` | Rate of the tf-based control loop |
| `map_frame` / `localized_frame` / `base_frame` | `map` / `slam_map` / `ego_racecar/base_link` | Frames used for the one-shot waypoint conversion and the live pose lookup |

`tools/raceline/build_speed_profile.py` (edit constants at the top of the file):

| Constant | Value | Meaning |
|---|---|---|
| `A_LAT_MAX` | `6.0` | Max lateral accel allowed in corners, m/s² — lower = slower/safer corners |
| `A_LONG_MAX` | `3.0` | Max accel/decel along the path, m/s² |
| `V_MIN` / `V_MAX` | `1.5` / `5.0` | Speed clamp, m/s |
| `SPLINE_SMOOTHING` | `2.5` | Higher = smoother fit, less faithful to the raw recorded path |

## Result

- `reactive_nav_node` centers the corridor and only switches to gap-avoidance steering when something is genuinely close ahead.
- SLAM (`slam_toolbox`) builds a map of the full Levine loop matching the ground-truth shape, saved as `levine_slam_map.pgm`/`.yaml`.
- The racing line (`raceline_final.csv`, 1237 points) comes from an actually-driven lap, not synthetic map processing — periodic-spline-smoothed with a curvature-based speed profile, projecting a lap time of **~13.7s** (down from ~48s at the original recorded pace).
- `pure_pursuit_node` tracks that line cleanly at up to 5 m/s, confirmed by direct observation in the simulator.
- `slam_toolbox` in localization mode successfully localizes against the saved map in real time — and `pure_pursuit_node` actually steers off that localized pose (not ground truth), confirmed working: a real, small offset between the simulator's ground truth and the SLAM map's own frame (~0.39m, ~0.1°) was detected and corrected for, with the car tracking the racing line cleanly afterward.
