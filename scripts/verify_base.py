#!/usr/bin/env python3
"""End-to-end smoke test for the ig_slam_bringup base stack.

Verifies:
  1. Simulation clock (/clock)
  2. LiDAR sensor (/scan) with valid finite ranges
  3. TF tree: map -> odom -> base_footprint -> base_scan
  4. SLAM occupancy grid (/map) with free, occupied, and unknown cells
  5. Ground-truth pose (/ground_truth/pose) and travel distance (/ground_truth/distance_traveled)
  6. Nav2 NavigateToPose action execution to a free cell discovered in /map
"""

import math
import sys
import time
from typing import Optional, Tuple

import re
import subprocess
from concurrent.futures import ThreadPoolExecutor

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64
import tf2_ros
import tf_transformations as tft


class BaseStackVerifier(Node):
    def __init__(self) -> None:
        super().__init__(
            'base_stack_verifier',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )

        self.clock_received = False
        self.scan_msg: Optional[LaserScan] = None
        self.odom_msg: Optional[Odometry] = None
        self.map_msg: Optional[OccupancyGrid] = None
        self.slam_pose_msg: Optional[PoseStamped] = None
        self.slam_path_msg: Optional[Path] = None
        self.gt_pose_msg: Optional[PoseStamped] = None
        self.gt_dist: Optional[float] = None

        self.robot_name = 'waffle_pi'
        self.gt_position_tolerance = 0.005  # meters
        self.gt_angle_tolerance = 0.5       # degrees

        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Clock, '/clock', self._on_clock, sensor_qos)
        self.create_subscription(LaserScan, '/scan', self._on_scan, sensor_qos)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(PoseStamped, '/slam/pose', self._on_slam_pose, 10)
        self.create_subscription(Path, '/slam/path', self._on_slam_path, 10)
        self.create_subscription(PoseStamped, '/ground_truth/pose', self._on_gt_pose, 10)
        self.create_subscription(Float64, '/ground_truth/distance_traveled', self._on_gt_dist, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')

    def _on_clock(self, _msg: Clock) -> None:
        self.clock_received = True

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan_msg = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_msg = msg

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg

    def _on_slam_pose(self, msg: PoseStamped) -> None:
        self.slam_pose_msg = msg

    def _on_slam_path(self, msg: Path) -> None:
        self.slam_path_msg = msg

    def _on_gt_pose(self, msg: PoseStamped) -> None:
        self.gt_pose_msg = msg

    def _on_gt_dist(self, msg: Float64) -> None:
        self.gt_dist = msg.data

    def wait_until(self, predicate, description: str, timeout_sec: float = 45.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                self.get_logger().info(f'[PASS] {description}')
                return True
        self.get_logger().error(f'[FAIL] Timed out waiting for: {description}')
        return False

    def lookup_robot_in_map(self) -> Optional[Tuple[float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time()
            )
            return (tf.transform.translation.x, tf.transform.translation.y)
        except Exception:
            return None

    def get_gazebo_pose(self):
        """Query the robot pose directly from Gazebo."""

        with ThreadPoolExecutor(max_workers=1) as executor:
            for attempt in range(3):
                future = executor.submit(
                    subprocess.run,
                    ['gz', 'model', '-m', self.robot_name, '--pose'],
                    capture_output=True,
                    text=True,
                    timeout=15.0,
                    check=True,
                )

                while not future.done() and rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.1)

                try:
                    result = future.result()

                    match = re.search(
                        r'Pose\s*\[ XYZ \(m\) \]\s*'
                        r'\[ RPY \(rad\) \]:\s*'
                        r'\[([^\]]+)\]\s*'
                        r'\[([^\]]+)\]',
                        result.stdout,
                    )

                    if match is None:
                        raise ValueError('Could not parse Gazebo pose')

                    position = tuple(map(float, match.group(1).split()))
                    orientation = tuple(map(float, match.group(2).split()))

                    if len(position) != 3 or len(orientation) != 3:
                        raise ValueError('Invalid Gazebo pose dimensions')

                    if not np.all(np.isfinite(position + orientation)):
                        raise ValueError('Non-finite Gazebo pose')

                    return position, orientation

                except (subprocess.SubprocessError, OSError, ValueError) as exc:
                    self.get_logger().warning(
                        f'Gazebo pose query attempt {attempt + 1}/3 failed: {exc}'
                    )

        return None

    @staticmethod
    def angular_error_deg(a: float, b: float) -> float:
        """Return the shortest angular difference in degrees."""
        delta = a - b

        return abs(math.degrees(
            math.atan2(math.sin(delta), math.cos(delta))
        ))

    def verify_ground_truth(self, stage: str) -> bool:
        """Compare published ground truth against Gazebo."""

        gazebo_pose = self.get_gazebo_pose()

        if gazebo_pose is None:
            self.get_logger().error(
                f'[FAIL] {stage} GT: Gazebo pose unavailable'
            )
            return False

        # Wait for a new ROS ground-truth sample.
        previous_pose = self.gt_pose_msg

        if not self.wait_until(
            lambda: (
                self.gt_pose_msg is not None
                and self.gt_pose_msg is not previous_pose
            ),
            f'{stage} GT fresh sample',
            timeout_sec=5.0,
        ):
            return False

        gz_position, gz_rpy = gazebo_pose

        msg = self.gt_pose_msg

        if msg.header.frame_id != 'world':
            self.get_logger().error(
                f'[FAIL] {stage} GT: expected world frame'
            )
            return False

        p = msg.pose.position
        q = msg.pose.orientation

        ros_position = (p.x, p.y, p.z)
        quaternion = (q.x, q.y, q.z, q.w)

        if (
            not np.all(np.isfinite(ros_position + quaternion))
            or not np.isclose(np.linalg.norm(quaternion), 1.0, atol=1e-3)
        ):
            self.get_logger().error(
                f'[FAIL] {stage} GT: invalid ROS pose'
            )
            return False

        ros_rpy = tft.euler_from_quaternion(quaternion)

        position_error = math.dist(gz_position, ros_position)

        angular_errors = [
            self.angular_error_deg(gz, ros)
            for gz, ros in zip(gz_rpy, ros_rpy)
        ]

        checks = [
            (
                'position',
                position_error * 1000,
                self.gt_position_tolerance * 1000,
                'mm',
            ),
            *[
                (axis, error, self.gt_angle_tolerance, 'deg')
                for axis, error in zip(
                    ('roll', 'pitch', 'yaw'),
                    angular_errors,
                )
            ],
        ]

        all_passed = True

        for name, error, tolerance, unit in checks:
            passed = error <= tolerance
            status = 'PASS' if passed else 'FAIL'

            log = (
                self.get_logger().info
                if passed else self.get_logger().error
            )

            log(
                f'[{status}] {stage} GT {name} error: '
                f'{error:.6f} {unit} '
                f'(limit {tolerance:.2f} {unit})'
            )

            all_passed = all_passed and passed

        return all_passed

    def pick_free_goal(
        self,
        robot_xy: Tuple[float, float],
        min_dist: float = 0.75,
        max_dist: float = 1.35,
        clearance_cells: int = 6,
    ) -> Optional[Tuple[float, float]]:
        """Find a free cell in /map with surrounding clearance at desired distance."""
        grid = self.map_msg
        if grid is None:
            return None

        w = grid.info.width
        h = grid.info.height
        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y

        data = np.asarray(grid.data, dtype=np.int16).reshape((h, w))
        best_goal = None
        best_score = float('inf')
        target_dist = 0.5 * (min_dist + max_dist)

        for r in range(clearance_cells, h - clearance_cells):
            for c in range(clearance_cells, w - clearance_cells):
                if data[r, c] != 0:
                    continue
                gx = ox + (c + 0.5) * res
                gy = oy + (r + 0.5) * res
                dist = math.hypot(gx - robot_xy[0], gy - robot_xy[1])
                if not (min_dist <= dist <= max_dist):
                    continue
                patch = data[
                    r - clearance_cells : r + clearance_cells + 1,
                    c - clearance_cells : c + clearance_cells + 1,
                ]
                # Require zero occupied cells in the robot clearance box and mostly observed free space
                if np.all(patch <= 0) and float(np.mean(patch == 0)) >= 0.6:
                    score = abs(dist - target_dist)
                    if score < best_score:
                        best_score = score
                        best_goal = (gx, gy)

        return best_goal

    def run(self) -> int:
        # 1. Clock
        if not self.wait_until(lambda: self.clock_received, '/clock topic active'):
            return 1

        # 2. Scan with finite readings
        def has_valid_scan() -> bool:
            if self.scan_msg is None:
                return False
            finite = [
                r
                for r in self.scan_msg.ranges
                if math.isfinite(r) and self.scan_msg.range_min <= r <= self.scan_msg.range_max
            ]
            return len(finite) >= 10

        if not self.wait_until(has_valid_scan, '/scan receiving valid finite LiDAR ranges'):
            return 1

        # 3. Odometry & Ground Truth
        if not self.wait_until(lambda: self.odom_msg is not None, '/odom topic active'):
            return 1
        if not self.wait_until(
            lambda: self.gt_pose_msg is not None and self.gt_dist is not None,
            '/ground_truth/pose and /ground_truth/distance_traveled active',
        ):
            return 1

        # 4. TF chain
        def has_tf_chain() -> bool:
            try:
                self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
                self.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
                self.tf_buffer.lookup_transform('base_footprint', 'base_scan', rclpy.time.Time())
                return True
            except Exception:
                return False

        if not self.wait_until(
            has_tf_chain, 'TF chain map -> odom -> base_footprint -> base_scan'
        ):
            return 1

        # 5. SLAM OccupancyGrid
        def has_valid_map() -> bool:
            if self.map_msg is None or len(self.map_msg.data) == 0:
                return False
            arr = np.asarray(self.map_msg.data, dtype=np.int16)
            return int(np.sum(arr == 0)) > 50 and int(np.sum(arr > 50)) > 10

        if not self.wait_until(
            has_valid_map, '/map publishing free and occupied cells from slam_toolbox'
        ):
            return 1

        def has_valid_slam_traj() -> bool:
            if self.slam_pose_msg is None or self.slam_path_msg is None:
                return False
            stamp = self.slam_pose_msg.header.stamp
            return (
                self.slam_pose_msg.header.frame_id == 'map'
                and (stamp.sec > 0 or stamp.nanosec > 0)
                and len(self.slam_path_msg.poses) >= 1
            )

        if not self.wait_until(
            has_valid_slam_traj, '/slam/pose and /slam/path active with sim timestamps'
        ):
            return 1

        arr_init = np.asarray(self.map_msg.data, dtype=np.int16)
        init_known = int(np.sum(arr_init >= 0))
        init_gt = (
            self.gt_pose_msg.pose.position.x,
            self.gt_pose_msg.pose.position.y,
        )
        self.get_logger().info(
            f'Initial map: {self.map_msg.info.width}x{self.map_msg.info.height} '
            f'(free={int(np.sum(arr_init == 0))}, occ={int(np.sum(arr_init > 50))}, '
            f'known={init_known}); GT start=({init_gt[0]:.2f}, {init_gt[1]:.2f})'
        )

        # 6. Nav2 lifecycle active & action server ready
        if not self.wait_until(
            lambda: self.nav_client.server_is_ready() and self.bt_state_client.service_is_ready(),
            'Nav2 navigate_to_pose action server advertised',
            timeout_sec=60.0,
        ):
            return 1

        bt_active = False
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and rclpy.ok():
            fut = self.bt_state_client.call_async(GetState.Request())
            req_end = time.monotonic() + 2.0
            while time.monotonic() < req_end and not fut.done():
                rclpy.spin_once(self, timeout_sec=0.05)
            if fut.done() and fut.result() is not None:
                if fut.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    bt_active = True
                    break
            time.sleep(0.25)

        if not bt_active:
            self.get_logger().error('[FAIL] Timed out waiting for bt_navigator to become ACTIVE')
            return 1
        self.get_logger().info('[PASS] Nav2 bt_navigator lifecycle state is ACTIVE')

        if not self.verify_ground_truth('Initial'):
            return 1

        if not self.wait_until(
            lambda: self.lookup_robot_in_map() is not None,
            'Robot pose available in map frame',
            timeout_sec=30.0,
        ):
            return 1
        robot_xy = self.lookup_robot_in_map()

        goal_xy = self.pick_free_goal(robot_xy)
        if goal_xy is None:
            # Relax clearance slightly if in a narrow corridor
            goal_xy = self.pick_free_goal(robot_xy, min_dist=0.6, max_dist=1.5, clearance_cells=4)
        if goal_xy is None:
            self.get_logger().error('[FAIL] Could not find a free navigable goal cell in /map')
            return 1

        yaw = math.atan2(goal_xy[1] - robot_xy[1], goal_xy[0] - robot_xy[0])
        qx, qy, qz, qw = tft.quaternion_from_euler(0.0, 0.0, yaw)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_xy[0]
        goal.pose.pose.position.y = goal_xy[1]
        goal.pose.pose.orientation.x = float(qx)
        goal.pose.pose.orientation.y = float(qy)
        goal.pose.pose.orientation.z = float(qz)
        goal.pose.pose.orientation.w = float(qw)

        self.get_logger().info(
            f'Sending Nav2 goal ({goal_xy[0]:.2f}, {goal_xy[1]:.2f}) from '
            f'({robot_xy[0]:.2f}, {robot_xy[1]:.2f})...'
        )
        send_future = self.nav_client.send_goal_async(goal)
        if not self.wait_until(
            lambda: send_future.done(), 'Nav2 goal accepted response', timeout_sec=15.0
        ):
            return 1

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('[FAIL] Nav2 rejected the goal')
            return 1

        result_future = goal_handle.get_result_async()
        if not self.wait_until(
            lambda: result_future.done(),
            'Nav2 NavigateToPose completed',
            timeout_sec=90.0,
        ):
            return 1

        result = result_future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            status = result.status if result is not None else 'None'
            self.get_logger().error(f'[FAIL] Nav2 finished with non-success status={status}')
            return 1

        # Spin briefly to let final map & ground-truth messages arrive
        end_spin = time.monotonic() + 2.0
        while time.monotonic() < end_spin:
            rclpy.spin_once(self, timeout_sec=0.1)

        if not self.verify_ground_truth('Final'):
            return 1

        final_gt = (
            self.gt_pose_msg.pose.position.x,
            self.gt_pose_msg.pose.position.y,
        )
        gt_disp = math.hypot(final_gt[0] - init_gt[0], final_gt[1] - init_gt[1])
        final_known = int(np.sum(np.asarray(self.map_msg.data, dtype=np.int16) >= 0))

        self.get_logger().info(
            f'Final GT=({final_gt[0]:.2f}, {final_gt[1]:.2f}), '
            f'displacement={gt_disp:.2f} m, distance_traveled={self.gt_dist:.2f} m, '
            f'known cells={init_known} -> {final_known}'
        )

        if gt_disp < 0.4:
            self.get_logger().error(f'[FAIL] Robot displacement too small ({gt_disp:.2f} m)')
            return 1

        self.get_logger().info('[PASS] All base stack checks succeeded!')
        return 0


def main() -> int:
    rclpy.init()
    node = BaseStackVerifier()
    try:
        return node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
