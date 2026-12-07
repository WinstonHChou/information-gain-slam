# Exploration Policy Design & Integration Notes

Working reference for what remains in the project (per [`doc/proposal.pdf`](proposal.pdf)) and how to integrate the exploration policy with the existing `ig_slam_bringup` base stack.

## 1. Current Status

**Completed (`ig_slam_bringup`):**
- Dockerized ROS 2 Jazzy + Gazebo Harmonic environment (`docker/turtlebot3.env`, localhost-only CycloneDDS + `GZ_IP=127.0.0.1`).
- TurtleBot3 Waffle Pi simulation (`sim.launch.py`) on `turtlebot3_house` (`world:=house`) and `turtlebot3_world` (`world:=world`).
- Online async `slam_toolbox` (`slam.launch.py`) publishing `/map` (0.05 m/cell) and `map -> odom` TF.
- Trimmed Nav2 stack (`navigation.launch.py`) tuned for Waffle Pi (`robot_radius: 0.22 m`, `allow_unknown: true`, `track_unknown_space: true`).
- Ground-truth evaluation publisher (`ground_truth_pose_node`) providing `/ground_truth/pose`, `/ground_truth/odom`, `/ground_truth/path`, and `/ground_truth/distance_traveled`.
- End-to-end headless smoke test (`./scripts/run_smoke_test.sh`).

## 2. Remaining Work

1. **Frontier Detection**
   - Subscribe to `/map`, detect free cells (`0`) adjacent to unknown cells (`-1`), cluster connected frontier cells, filter out small/noisy clusters, and compute safe candidate viewpoints (pulled slightly into free space to respect Waffle Pi's `0.22 m` radius).
2. **Exploration Policies (to Compare)**
   - **Nearest Frontier (Baseline):** select the reachable frontier with minimum travel cost $d(f)$.
   - **Information Gain:** estimate expected newly observable unknown area $\widehat{IG}(f)$ from each candidate via 2D raycasting (up to Waffle Pi's `3.5 m` LiDAR range, terminating at occupied cells `100`), and rank candidates via:

     $$U(f) = \frac{\widehat{IG}(f)}{d(f) + \varepsilon}$$

3. **Exploration Executive (Control Loop)**
   - Dispatch the selected frontier goal to Nav2, monitor progress, cancel/re-select when a goal is reached, timed out, or already explored, blacklist unreachable/failed frontiers, and terminate when no valid frontiers remain (or a time/distance budget is reached).
4. **Probabilistic Localization & Mapping Hook (as Scoped by the Team)**
   - Either build on `slam_toolbox` (`/map`, `map -> odom`, `/pose` with covariance) or plug in a custom probabilistic localization/occupancy-grid node by launching `base.launch.py enable_slam:=false` and publishing the same `/map` + `map -> odom` interface.
5. **Evaluation & Benchmarking**
   - Run matched trials of both policies on `world:=house` and `world:=world` (same initial pose/conditions) and log:
     - **Map coverage:** known cells / $\text{m}^2$ vs. time and vs. travel distance.
     - **Travel distance:** `/ground_truth/distance_traveled`.
     - **Localization accuracy (ATE):** `map -> base_footprint` TF vs. `/ground_truth/path`.
     - **Decision latency:** per-step compute time for nearest-frontier vs. information-gain scoring.
6. **Optional Extension**
   - Learned map prediction (MapEx-inspired) to infer structure in unknown space prior to raycasting.

## 3. Integrating the Exploration Policy into This Stack

Add a separate ROS 2 package alongside `ig_slam_bringup` — e.g., `src/ig_slam_exploration/` (and optionally `src/ig_slam_eval/` for logging/plotting) — keeping the base bringup decoupled.

```text
ig_slam_bringup (base.launch.py)                 ig_slam_exploration
┌─────────────────────────────────────┐          ┌──────────────────────────────────┐
│ slam_toolbox                        │──/map───▶│ Frontier Detector                │
│   publishes /map, map -> odom       │──/tf────▶│   (free/unknown clustering)      │
│                                     │          │            │                     │
│ Nav2 planner_server                 │◀─action─▶│ Policy Scorer                    │
│   /compute_path_to_pose (optional)  │  d(f)    │   nearest  OR  IG(f)/(d(f)+eps)  │
│                                     │          │            │                     │
│ Nav2 bt_navigator                   │◀─action──│ Exploration Executive            │
│   /navigate_to_pose                 │  goal    │   dispatch / cancel / blacklist  │
│                                     │          └──────────────────────────────────┘
│ ground_truth_pose_node              │──/ground_truth/{path,distance_traveled}──▶ Eval Logger
└─────────────────────────────────────┘
```

### ROS 2 Interfaces

| Direction | Interface | Type / Notes |
| --- | --- | --- |
| Input | `/map` | `nav_msgs/msg/OccupancyGrid` (`TRANSIENT_LOCAL` + `RELIABLE` QoS; `-1` unknown, `0` free, `100` occupied, `0.05 m/cell`) |
| Input | TF `map -> base_footprint` | Current robot pose in `map` frame via `tf2_ros` |
| Input (optional) | `/global_costmap/costmap` | Reject candidate goals inside inflated obstacles |
| Input (optional) | `/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` from `slam_toolbox` |
| Action | `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` — true navigable path length $d(f)$ and reachability check (can be run on top-$K$ candidates) |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` — send/cancel selected frontier goal (use `tf_transformations as tft` for orientation) |
| Output (viz) | `/exploration/frontiers` | `visualization_msgs/msg/MarkerArray` — candidate frontiers & scores in RViz2 |
| Eval Inputs | `/ground_truth/path`, `/ground_truth/distance_traveled` | Map-aligned reference trajectory and cumulative meters traveled |

### Suggested Launch Workflow

Keep policy selection parameterized so experiments are repeatable with one command:

```bash
# Terminal 1: base simulation + SLAM + Nav2
ros2 launch ig_slam_bringup base.launch.py world:=house

# Terminal 2: run either exploration policy against the same base stack
ros2 launch ig_slam_exploration explore.launch.py policy:=nearest
# or
ros2 launch ig_slam_exploration explore.launch.py policy:=info_gain
```

For automated headless benchmarks, wrap `base.launch.py headless:=true use_rviz:=false`, the explorer node, and an evaluation logger in a single experiment launch file or script.
