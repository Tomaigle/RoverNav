import numpy as np
import pytest

from rover_nav.lane_logic import LaneFollower


def line(y):
    xs = np.arange(0, 3, 0.05)
    return np.column_stack([xs, np.full_like(xs, y)])


def follow(*lines):
    return LaneFollower(width=1.2, lookahead=1.5).update(np.vstack(lines))


def test_stright_line():
    target = follow(line(0.6), line(-0.6))
    assert target is not None
    assert target.x == pytest.approx(1.5, abs=0.05)
    assert target.y == pytest.approx(0.0, abs=0.05)
    assert target.heading == pytest.approx(0.0, abs=0.05)


def test_left_line_only():
    target = follow(line(0.6))
    assert target is not None
    assert target.y == pytest.approx(0.0, abs=0.05)


def test_shifted_lane():
    target = follow(line(0.9), line(-0.3))
    assert target is not None
    assert target.y == pytest.approx(0.3, abs=0.05)


def test_no_lines():
    assert LaneFollower(1.2, 1.5).update(np.empty((0, 2))) is None
