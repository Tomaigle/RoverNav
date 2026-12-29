import math

import pytest
from rover_nav.stops import SignTracker


def make_tracker(**overrides):
    defaults = {
        "min_hits": 3,
        "dedupe_radius": 1.5,
        "rearm_distance": 3.0,
        "max_side": 1.5,
        "max_behind": 0.3,
    }
    return SignTracker(**(defaults | overrides))


def tracker(x, y, hits=3):
    t = make_tracker()
    for _ in range(hits):
        t.observe(x, y, 0.0)
    return t


def test_sign_ahead():
    assert tracker(2, -1).ahead(0, 0, 0) == (0, pytest.approx(2.0))


def test_rotated_rover():
    assert tracker(1, 2).ahead(0, 0, math.pi / 2) == (0, pytest.approx(2.0))


def test_behind_or_far_to_side():
    assert tracker(2, -1).ahead(4, 0, 0) is None
    assert tracker(2, -2).ahead(0, 0, 0) is None


def test_too_few_hits():
    assert tracker(2, -1, hits=2).ahead(0, 0, 0) is None


def test_done_then_rearmed():
    t = tracker(2, -1)
    t.mark_done(0)
    assert t.ahead(0, 0, 0) is None
    assert t.ahead(0, 0, 0) is None
    assert t.ahead(-2, 0, 0) == (0, pytest.approx(4.0))
    assert t.ahead(0, 0, 0) == (0, pytest.approx(2.0))


def test_nearest_of_two():
    t = make_tracker()
    for _ in range(3):
        t.observe(5, -1, 0.0)
    for _ in range(3):
        t.observe(2, -1, 0.0)

    assert t.ahead(0, 0, 0) == (1, pytest.approx(2.0))


def test_stale_candidate_restarts():
    t = tracker(2, -1, hits=2)
    t.observe(2, -1, 5.0)
    assert t.ahead(0, 0, 0) is None
    t.observe(2, -1, 5.1)
    t.observe(2, -1, 5.2)
    assert t.ahead(0, 0, 0) == (0, pytest.approx(2.0))


def test_confirmed_sign_does_not_expire():
    t = tracker(2, -1)
    t.observe(2, -1, 60.0)
    assert t.ahead(0, 0, 0) == (0, pytest.approx(2.0))
