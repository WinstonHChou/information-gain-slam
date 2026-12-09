import math

from ig_slam_bringup.ground_truth_pose_node import accumulate_travel_distance
from ig_slam_bringup.slam_pose_node import should_append_path_pose


def test_should_append_path_pose_translation_and_rotation():
    assert should_append_path_pose(None, 0.0, 0.0, 0.0, min_step_m=0.05, min_yaw_rad=0.1)

    last = (1.0, 2.0, 0.0)
    # Small jitter ignored
    assert not should_append_path_pose(last, 1.01, 2.01, 0.05, min_step_m=0.05, min_yaw_rad=0.1)
    # Translation triggers append
    assert should_append_path_pose(last, 1.06, 2.0, 0.0, min_step_m=0.05, min_yaw_rad=0.1)
    # Pure in-place rotation triggers append (including wrap-around near +/-pi)
    assert should_append_path_pose(last, 1.0, 2.0, 0.15, min_step_m=0.05, min_yaw_rad=0.1)
    assert not should_append_path_pose(
        (0.0, 0.0, math.pi - 0.02),
        0.0,
        0.0,
        -math.pi + 0.02,
        min_step_m=0.05,
        min_yaw_rad=0.1,
    )


def test_accumulate_travel_distance_preserves_slow_motion():
    anchor = (0.0, 0.0)
    total = 0.0
    # 20 tiny steps of 5e-5 m = 0.001 m total (previously dropped by unconditional anchor update)
    for i in range(1, 21):
        anchor, delta = accumulate_travel_distance(anchor, i * 5e-5, 0.0, min_step_m=1e-4)
        total += delta
    assert math.isclose(total, 0.001, abs_tol=1e-9)

    # Teleport spike re-anchors without adding spike distance
    anchor, delta = accumulate_travel_distance(anchor, 10.0, 0.0, min_step_m=1e-4, max_step_m=2.0)
    assert delta == 0.0
    assert anchor == (10.0, 0.0)
