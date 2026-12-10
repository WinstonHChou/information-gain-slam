"""Occupancy grid geometry and planned-path validation helpers."""

import math
from typing import Any, Optional, Sequence, Tuple


def origin_yaw(origin: Any) -> float:
    """Extract planar yaw (radians) from a geometry_msgs/Pose origin."""
    q = origin.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def grid_to_map(row: int, col: int, map_info: Any) -> Tuple[float, float]:
    """Convert (row, col) occupancy grid indices to (x, y) cell center in map frame."""
    res = float(map_info.resolution)
    if res <= 0.0:
        raise ValueError(f'Map resolution must be positive, got {res}')
    if not (0 <= row < map_info.height and 0 <= col < map_info.width):
        raise ValueError(
            f'Grid index ({row}, {col}) out of bounds for {map_info.height}x{map_info.width}'
        )

    x_local = (col + 0.5) * res
    y_local = (row + 0.5) * res
    yaw = origin_yaw(map_info.origin)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)

    ox = float(map_info.origin.position.x)
    oy = float(map_info.origin.position.y)
    return (
        ox + cos_y * x_local - sin_y * y_local,
        oy + sin_y * x_local + cos_y * y_local,
    )


def map_to_grid(x: float, y: float, map_info: Any) -> Optional[Tuple[int, int]]:
    """Convert (x, y) map coordinates to (row, col) grid indices, or None if out of bounds."""
    res = float(map_info.resolution)
    if res <= 0.0:
        raise ValueError(f'Map resolution must be positive, got {res}')

    dx = x - float(map_info.origin.position.x)
    dy = y - float(map_info.origin.position.y)
    yaw = origin_yaw(map_info.origin)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)

    x_local = cos_y * dx + sin_y * dy
    y_local = -sin_y * dx + cos_y * dy

    col = math.floor(x_local / res)
    row = math.floor(y_local / res)
    if 0 <= row < map_info.height and 0 <= col < map_info.width:
        return (row, col)
    return None


def is_valid_path_endpoint(
    path_poses: Sequence[Any],
    goal_x: float,
    goal_y: float,
    tolerance_m: float,
) -> bool:
    """Return True if path is non-empty and terminates within tolerance_m of (goal_x, goal_y)."""
    if not path_poses or tolerance_m < 0.0:
        return False
    end = path_poses[-1].pose.position
    return math.hypot(end.x - goal_x, end.y - goal_y) <= tolerance_m


def compute_path_length(path_poses: Sequence[Any]) -> float:
    """Compute cumulative 2D Euclidean length of a planned nav_msgs/Path."""
    if len(path_poses) < 2:
        return 0.0
    total = 0.0
    prev = path_poses[0].pose.position
    for pose_stamped in path_poses[1:]:
        curr = pose_stamped.pose.position
        total += math.hypot(curr.x - prev.x, curr.y - prev.y)
        prev = curr
    return total
