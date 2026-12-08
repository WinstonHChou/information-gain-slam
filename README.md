# Information Gain SLAM

Active SLAM with information-gain-driven autonomous exploration in ROS 2 Jazzy + Gazebo Harmonic.  
Probabilistic Robotics, Columbia University, Fall 2026 — [`doc/proposal.pdf`](doc/proposal.pdf).

## What We Have Right Now

A reproducible Dockerized base stack (`ig_slam_bringup`) for **TurtleBot3 Waffle Pi** (`TURTLEBOT3_MODEL=waffle_pi`):

- **Simulation (`sim.launch.py`)**: Gazebo Harmonic with `turtlebot3_house` (default) and `turtlebot3_world`, bridging `/clock`, `/scan`, `/odom`, `/tf`, `/imu`, `/cmd_vel`, `/joint_states`, `/camera/*`, and `/gazebo/dynamic_poses`.
- **SLAM (`slam.launch.py`)**: `slam_toolbox` (online async) building the 2D occupancy grid `/map` (0.05 m/cell) and publishing `map -> odom`.
- **Navigation (`navigation.launch.py`)**: Nav2 tuned for Waffle Pi (`robot_radius: 0.22 m`) and live SLAM (`allow_unknown: true`, `track_unknown_space: true`).
- **Ground Truth (`ground_truth_pose_node`)**: Republishes Gazebo ground-truth pose (`/ground_truth/pose`, `/ground_truth/odom`), map-aligned path (`/ground_truth/path`), and cumulative travel distance (`/ground_truth/distance_traveled`) using `tf_transformations`.
- **Environment & Networking**: Shared defaults live in `docker/turtlebot3.env`, with localhost-only CycloneDDS (`docker/cyclonedds.xml`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) and `GZ_IP=127.0.0.1` so no DDS/Gazebo traffic leaves the machine.
- **Verification**: `./scripts/run_smoke_test.sh` runs an end-to-end headless check of sensors, TF, SLAM `/map`, ground truth, and Nav2 `NavigateToPose`.

## TF Tree

```text
map
 └── odom                                  # slam_toolbox (online async)
      └── base_footprint                   # Gazebo DiffDrive via ros_gz_bridge (/tf)
           └── base_link                   # robot_state_publisher (waffle_pi URDF)
                ├── base_scan              # 360° LiDAR (0.12–3.5 m)
                ├── imu_link               # IMU
                ├── wheel_left_link        # dynamic (/joint_states)
                ├── wheel_right_link       # dynamic (/joint_states)
                ├── caster_back_left_link
                ├── caster_back_right_link
                └── camera_link
                     └── camera_rgb_frame
                          └── camera_rgb_optical_frame
```

> `world` is used as `frame_id` on `/ground_truth/pose` and `/ground_truth/odom` only and is intentionally **not** connected to the TF tree so SLAM and Nav2 remain decoupled from simulation ground truth. `/ground_truth/path` is expressed in `map` relative to the initial spawn pose.

## Key Interfaces (for Exploration & Evaluation)

- **Map**: `/map` (`nav_msgs/msg/OccupancyGrid`, `-1` unknown, `0` free, `100` occupied)
- **Sensors**: `/scan`, `/odom`, `/imu`, `/camera/image_raw`
- **Nav2 actions**: `/navigate_to_pose`, `/compute_path_to_pose`
- **Ground truth**: `/ground_truth/pose`, `/ground_truth/odom`, `/ground_truth/path`, `/ground_truth/distance_traveled`

## Quickstart

```bash
# 1. Build image & workspace
docker compose build
docker compose run --rm dev colcon build --symlink-install

# 2. Run headless smoke test (house or world)
./scripts/run_smoke_test.sh house

# 3. Launch full stack with Gazebo GUI + RViz2
xhost +local:docker
docker compose run --rm dev ros2 launch ig_slam_bringup base.launch.py
```

Common `base.launch.py` arguments: `world:=house|world`, `headless:=true|false`, `use_rviz:=true|false`, `enable_slam:=true|false`, `enable_nav2:=true|false`, `x_pose`, `y_pose`, `yaw`.

## Acknowledgments

AI coding assistance was used to help set up the base project infrastructure (Docker environment, Gazebo/ROS 2 bringup scaffolding, and configuration). The core active localization, frontier detection, and information-gain exploration policies are designed and implemented by the team.
