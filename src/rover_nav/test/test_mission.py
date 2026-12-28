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
    assert m.state == State.IDLE


def test_approaching():
    m = Mission()
    assert m.update(T, 10.0, stop=(0, 1.5), speed=0.5).target == T
    assert m.state == State.APPROACHING


def test_timer_waits_for_standstill():
    m = Mission(stop_duration=3.0)
    assert m.update(T, 10.0, stop=(0, 0.4), speed=0.5).target is None
    m.update(T, 20.0, stop=(0, 0.3), speed=0.3)
    assert m.state == State.WAITING


def test_full_stop():
    m = Mission(stop_duration=3.0)
    m.update(T, 10.0, stop=(0, 0.4), speed=0.5)
    m.update(T, 11.0, stop=(0, 0.3), speed=0.0)
    assert m.update(T, 13.9, stop=(0, 0.3)).target is None

    command = m.update(T, 14.0, stop=(0, 0.3))
    assert command.target == T
    assert command.done_sign == 0
    assert m.state == State.DRIVING
