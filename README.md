# F1Tenth Racing (RoboRacer)

Autonomous racing software for the F1Tenth (RoboRacer) competition, built in simulation on ROS 2 Foxy. Solo project, three milestones: reactive control, SLAM + path tracking, and full integration.

## Project structure

```
src/                    ROS 2 packages (the actual code, single source of truth)
  wall_follow/          Milestone 1 — two-ray PID wall-following controller
  follow_the_gap/       Milestone 2 — Follow-the-Gap reactive avoidance + the corridor-centering merge actually driven
  raceline_recorder/    Milestone 2 — records a driven lap's odometry, used to build the racing line
  pure_pursuit/         Milestone 2 — Pure Pursuit path tracking, driven off slam_toolbox's localized pose
  slam_config/          slam_toolbox params (mapping + localization), the saved map, and the final racing line
  f1tenth_gym_ros/      NOT in this repo — clone separately, see patches/README.md

tools/raceline/         Offline scripts: recorded lap -> trimmed loop -> curvature-based speed profile -> racing line CSV
patches/                Patch for the vendored simulator (two real bugs fixed + Dockerfile/compose/rviz tweaks)
milestone1/             Milestone 1 README (full report kept locally, not in this repo)
milestone2/             Milestone 2 README (full report kept locally, not in this repo)
```

## Milestones

- **[Milestone 1 — Basic Vehicle Control and Environment Setup](milestone1/README.md)**: simulation environment setup, LiDAR-based wall-following with a two-ray PID controller. Completes a full loop of the Levine map at ~1.5 m/s using only `/scan`, no map.
- **[Milestone 2 — Sensor Integration and Navigation](milestone2/README.md)**: Follow-the-Gap reactive avoidance, SLAM mapping with `slam_toolbox`, a racing line derived from an actual recorded lap with a curvature-based speed profile, Pure Pursuit path tracking, and real localization against the saved map (Pure Pursuit drives off the localized pose, not ground truth).

## Setup

1. **Clone the simulator** (not vendored here) and apply the patch:
   ```bash
   cd src && git clone https://github.com/f1tenth/f1tenth_gym_ros && cd f1tenth_gym_ros
   git apply ../../patches/f1tenth_gym_ros.patch
   ```
2. **Build and run** (Ubuntu 24.04 host, ROS 2 Foxy inside Docker — see `patches/README.md` for why):
   ```bash
   cd src/f1tenth_gym_ros && docker compose up -d
   docker exec -it f1tenth_gym_ros-sim-1 bash
   source /opt/ros/foxy/setup.bash && source /sim_ws/install/local_setup.bash
   ros2 launch f1tenth_gym_ros gym_bridge_launch.py
   ```
3. **Build the custom packages** (second shell into the same container):
   ```bash
   docker exec -it f1tenth_gym_ros-sim-1 bash
   source /opt/ros/foxy/setup.bash && cd /sim_ws
   colcon build --packages-select wall_follow follow_the_gap raceline_recorder pure_pursuit
   source install/local_setup.bash
   ```
4. Watch the simulator at `http://localhost:8080/vnc.html`.

See each milestone's README for exact run commands for that milestone's nodes.

## Result

The car autonomously drives the full Levine loop, having built its own map from scratch with SLAM, computed an optimized racing line from an actually-driven lap (~13.7s projected lap time), and tracks that line with Pure Pursuit at up to 5 m/s — steering off `slam_toolbox`'s real localized pose, not the simulator's ground truth.
