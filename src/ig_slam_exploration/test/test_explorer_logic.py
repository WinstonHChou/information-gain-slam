import math
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
import numpy as np

from ig_slam_exploration.explorer_node import classify_plan_result
from ig_slam_exploration.policy_interface import (
    ExplorationContext,
    POLICIES,
    temporary_goal_policy,
)


def _pose(x: float, y: float):
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0)))


def test_classify_plan_result():
    poses = [_pose(0.0, 0.0), _pose(1.0, 0.4)]

    outcome, length = classify_plan_result(
        GoalStatus.STATUS_SUCCEEDED,
        ComputePathToPose.Result.NONE,
        poses,
        goal_x=1.0,
        goal_y=0.8,
        endpoint_tolerance_m=0.55,
    )
    assert outcome == 'valid'
    assert length is not None and abs(length - math.hypot(1.0, 0.4)) < 1e-9

    # Endpoint beyond tolerance -> bad_goal (blacklist)
    outcome, _ = classify_plan_result(
        GoalStatus.STATUS_SUCCEEDED,
        ComputePathToPose.Result.NONE,
        poses,
        goal_x=2.0,
        goal_y=0.4,
        endpoint_tolerance_m=0.55,
    )
    assert outcome == 'bad_goal'

    # Destination planner failures -> bad_goal
    for code in (
        ComputePathToPose.Result.GOAL_OUTSIDE_MAP,
        ComputePathToPose.Result.GOAL_OCCUPIED,
        ComputePathToPose.Result.NO_VALID_PATH,
    ):
        outcome, _ = classify_plan_result(
            GoalStatus.STATUS_ABORTED, code, [], 1.0, 0.0, 0.55
        )
        assert outcome == 'bad_goal'

    # Infrastructure / TF failures -> infra_error (must NOT blacklist)
    for code in (
        ComputePathToPose.Result.TF_ERROR,
        ComputePathToPose.Result.START_OCCUPIED,
        ComputePathToPose.Result.TIMEOUT,
        ComputePathToPose.Result.UNKNOWN,
    ):
        outcome, _ = classify_plan_result(
            GoalStatus.STATUS_ABORTED, code, [], 1.0, 0.0, 0.55
        )
        assert outcome == 'infra_error'


def test_temporary_goal_policy_selects_free_cell_and_respects_blacklist():
    w, h = 40, 40
    data = np.zeros((h, w), dtype=np.int16)
    map_msg = SimpleNamespace(
        info=SimpleNamespace(
            width=w,
            height=h,
            resolution=0.05,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        ),
        data=data.ravel().tolist(),
    )

    blocked = set()
    ctx = ExplorationContext(
        map_msg=map_msg,
        robot_pose=(1.0, 1.0, 0.0),
        rng=np.random.default_rng(42),
        is_blacklisted=lambda x, y: any(math.hypot(x - bx, y - by) <= 0.6 for bx, by in blocked),
    )

    cand = temporary_goal_policy(ctx)
    assert cand is not None
    assert 0.75 <= math.hypot(cand.x - 1.0, cand.y - 1.0) <= 1.5

    # Blacklist everything in range -> returns None
    blocked.add((1.0, 1.0))
    ctx.is_blacklisted = lambda x, y: math.hypot(x - 1.0, y - 1.0) <= 2.0
    assert temporary_goal_policy(ctx) is None
    assert 'temporary_goal' in POLICIES
