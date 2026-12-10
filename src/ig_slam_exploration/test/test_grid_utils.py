import math
from types import SimpleNamespace

import pytest

from ig_slam_exploration.grid_utils import (
    compute_path_length,
    grid_to_map,
    is_valid_path_endpoint,
    map_to_grid,
)


def _make_map_info(
    width: int = 10,
    height: int = 8,
    resolution: float = 0.05,
    ox: float = 0.0,
    oy: float = 0.0,
    yaw: float = 0.0,
):
    half = 0.5 * yaw
    return SimpleNamespace(
        width=width,
        height=height,
        resolution=resolution,
        origin=SimpleNamespace(
            position=SimpleNamespace(x=ox, y=oy, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
        ),
    )


def _make_pose(x: float, y: float):
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0)))


def test_grid_to_map_cell_center_and_roundtrip():
    info = _make_map_info(width=20, height=15, resolution=0.1, ox=-1.0, oy=2.5, yaw=0.0)
    x, y = grid_to_map(3, 4, info)
    assert math.isclose(x, -1.0 + 4.5 * 0.1, abs_tol=1e-9)
    assert math.isclose(y, 2.5 + 3.5 * 0.1, abs_tol=1e-9)
    assert map_to_grid(x, y, info) == (3, 4)


def test_map_boundaries():
    info = _make_map_info(width=10, height=8, resolution=0.05, ox=0.0, oy=0.0, yaw=0.0)
    assert map_to_grid(0.0, 0.0, info) == (0, 0)
    assert map_to_grid(0.4999, 0.3999, info) == (7, 9)

    assert map_to_grid(-1e-6, 0.1, info) is None
    assert map_to_grid(0.1, -1e-6, info) is None
    assert map_to_grid(0.5, 0.1, info) is None
    assert map_to_grid(0.1, 0.4, info) is None

    with pytest.raises(ValueError):
        grid_to_map(8, 0, info)
    with pytest.raises(ValueError):
        grid_to_map(0, 10, info)
    with pytest.raises(ValueError):
        grid_to_map(-1, 0, info)


def test_rotated_origin_roundtrip():
    for yaw in (math.pi / 2.0, -math.pi / 4.0, math.pi):
        info = _make_map_info(width=12, height=10, resolution=0.2, ox=3.0, oy=-1.5, yaw=yaw)
        for row, col in ((0, 0), (0, 11), (9, 0), (5, 7), (9, 11)):
            x, y = grid_to_map(row, col, info)
            assert map_to_grid(x, y, info) == (row, col)


def test_rotated_origin_90deg_coordinates():
    info = _make_map_info(width=10, height=10, resolution=0.5, ox=1.0, oy=2.0, yaw=math.pi / 2.0)
    x, y = grid_to_map(row=0, col=2, map_info=info)
    # Local center is (1.25, 0.25); rotated +90 deg gives (-0.25, 1.25)
    assert math.isclose(x, 1.0 - 0.25, abs_tol=1e-9)
    assert math.isclose(y, 2.0 + 1.25, abs_tol=1e-9)
    assert map_to_grid(1.0 + 0.1, 2.0 + 0.1, info) is None


def test_path_endpoint_validation_and_length():
    poses = [_make_pose(0.0, 0.0), _make_pose(1.0, 0.0), _make_pose(1.0, 0.8)]
    assert math.isclose(compute_path_length(poses), 1.8, abs_tol=1e-9)
    assert compute_path_length([]) == 0.0
    assert compute_path_length([_make_pose(1.0, 2.0)]) == 0.0

    # Nav2 may stop within planner tolerance (e.g. 0.45 m away from requested goal)
    assert is_valid_path_endpoint(poses, 1.0, 1.25, tolerance_m=0.5)
    assert not is_valid_path_endpoint(poses, 1.0, 1.4, tolerance_m=0.5)
    assert not is_valid_path_endpoint([], 1.0, 0.8, tolerance_m=0.5)
