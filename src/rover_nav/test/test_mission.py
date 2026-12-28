from rover_nav.lane_logic import Target
from rover_nav.mission import Mission, State

T = Target(1.5, 0, 0)


def test_short_dropout():
    m = Mission()
    m.update(T, 10.0)
    assert m.update(None, 10.3).target == T
    assert m.state == State.DRIVING


def test_lost_after_timeout():
    m = Mission()
    m.update(T, 10.0)
    assert m.update(None, 12.3).target is None
    assert m.state == State.LOST


def test_stopped_before_first_target():
    m = Mission()
    assert m.update(None, 0.3).target is None
    assert m.state == State.STOPPED
