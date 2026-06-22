# Milestone 1 — Basic Vehicle Control and Environment Setup

F1Tenth (RoboRacer) competition project. This folder contains everything for Milestone 1: a working simulation environment and a LiDAR-based wall-following controller that drives the car autonomously around the Levine Hall loop.

## Contents

- [`../src/wall_follow/`](../src/wall_follow/) — the ROS 2 package implementing the wall-following controller.
- `REPORT.md` — the milestone report (goals, approach, challenges, results) — not tracked in this repo, kept locally.

A much more detailed, beginner-friendly write-up (ROS 2 basics, control theory, full code walkthrough, anticipated exam questions) is kept locally, not in this repo.

## Environment

- Ubuntu 24.04 host, ROS 2 Foxy running inside Docker (the official [f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros) simulator targets Foxy/Ubuntu 20.04). Clone it separately into `src/f1tenth_gym_ros` — it's not vendored in this repo (see the root `README.md`).
- This package lives in [`../src/wall_follow`](../src/wall_follow).
- Visual access to the simulator via noVNC at `http://localhost:8080/vnc.html`.

## How to run

1. Bring up the simulator containers:
   ```bash
   cd ~/f1tenth_ws/src/f1tenth_gym_ros
   docker compose up -d
   ```
2. Launch the gym bridge (simulator + RViz) inside the container:
   ```bash
   docker exec -it f1tenth_gym_ros-sim-1 bash
   source /opt/ros/foxy/setup.bash
   source /sim_ws/install/local_setup.bash
   ros2 launch f1tenth_gym_ros gym_bridge_launch.py
   ```
3. In a second terminal, build and run the wall-follow node:
   ```bash
   docker exec -it f1tenth_gym_ros-sim-1 bash
   source /opt/ros/foxy/setup.bash
   cd /sim_ws && colcon build --packages-select wall_follow
   source install/local_setup.bash
   ros2 run wall_follow wall_follow_node
   ```
4. Open `http://localhost:8080/vnc.html` in a browser to watch the car drive.

## Tunable parameters

All declared as ROS 2 parameters on `wall_follow_node` (override with `--ros-args -p name:=value`):

| Parameter | Default | Meaning |
|---|---|---|
| `side` | `left` | Which wall to follow (`left` or `right`) |
| `desired_distance` | `1.0` | Target distance from the wall, in meters |
| `lookahead` | `1.0` | How far ahead (meters) the controller projects the car's position |
| `theta_deg` | `50.0` | Angle between the two LiDAR rays used to estimate the wall angle |
| `kp`, `ki`, `kd` | `1.0`, `0.0`, `0.12` | PID gains for steering |
| `max_speed` | `1.5` | Top speed, m/s |
| `max_steering_angle` | `0.4189` | Steering clamp, radians (~24°, the simulator's physical limit) |

## Result

Verified by tracking `/ego_racecar/odom` over a full run: the car completes a full loop of the Levine map at a sustained ~1.5 m/s without stalling or colliding, using only LiDAR + PID (no map, no path planning).
