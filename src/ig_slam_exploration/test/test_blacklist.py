from ig_slam_exploration.blacklist import GoalBlacklist


def test_blacklist_radius_matching():
    bl = GoalBlacklist(radius_m=0.5, expiration_sec=60.0)
    bl.add(2.0, -1.0, now_sec=10.0)

    assert bl.is_blacklisted(2.0, -1.0, now_sec=10.0)
    assert bl.is_blacklisted(2.3, -1.3, now_sec=20.0)  # dist = sqrt(0.18) ~= 0.424 <= 0.5
    assert not bl.is_blacklisted(2.4, -1.4, now_sec=20.0)  # dist = sqrt(0.32) ~= 0.566 > 0.5
    assert not bl.is_blacklisted(5.0, 5.0, now_sec=20.0)


def test_blacklist_expiration():
    bl = GoalBlacklist(radius_m=0.5, expiration_sec=30.0)
    bl.add(1.0, 1.0, now_sec=100.0)
    bl.add(-2.0, 0.0, now_sec=115.0)

    assert bl.is_blacklisted(1.1, 1.0, now_sec=129.9)
    assert len(bl) == 2

    # First entry expires at t=130.0; second remains active until t=145.0
    assert not bl.is_blacklisted(1.1, 1.0, now_sec=130.0)
    assert bl.is_blacklisted(-2.0, 0.0, now_sec=130.0)
    assert len(bl) == 1

    assert not bl.is_blacklisted(-2.0, 0.0, now_sec=145.0)
    assert len(bl) == 0


def test_blacklist_zero_expiration_never_retains():
    bl = GoalBlacklist(radius_m=1.0, expiration_sec=0.0)
    bl.add(0.0, 0.0, now_sec=5.0)
    assert not bl.is_blacklisted(0.0, 0.0, now_sec=5.0)
    assert len(bl) == 0
