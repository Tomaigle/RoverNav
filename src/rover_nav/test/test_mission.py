from rover_nav.lane_logic import Target
from rover_nav.mission import Mission, State

T = Target(1.5, 0, 0)


def make_mission(**overrides) -> Mission:
    defaults = {
        "stop_duration": 3.0,
        "stop_offset": 0.5,
        "lost_timeout": 1.0,
        "approach_distance": 2.0,
    }
    return Mission(**(defaults | overrides))


def test_short_dropout():
    m = make_mission()
    m.update(T, 10.0)
    assert m.update(None, 10.3).target == T
    assert m.state == State.DRIVING


def test_lost_after_timeout():
    m = make_mission()
    m.update(T, 10.0)
    assert m.update(None, 12.3).target is None
    assert m.state == State.LOST


def test_stopped_before_first_target():
    m = make_mission()
    assert m.update(None, 0.3).target is None
    assert m.state == State.IDLE


def test_approaching():
    m = make_mission()
    assert m.update(T, 10.0, stop=(0, 1.5), speed=0.5).target == T
    assert m.state == State.APPROACHING


def test_timer_waits_for_standstill():
    m = make_mission()
    assert m.update(T, 10.0, stop=(0, 0.4), speed=0.5).target is None
    m.update(T, 20.0, stop=(0, 0.3), speed=0.3)
    assert m.state == State.WAITING


def test_full_stop():
    m = make_mission()
    m.update(T, 10.0, stop=(0, 0.4), speed=0.5)
    m.update(T, 11.0, stop=(0, 0.3), speed=0.0)
    assert m.update(T, 13.9, stop=(0, 0.3)).target is None

    command = m.update(T, 14.0, stop=(0, 0.3))
    assert command.target == T
    assert command.done_sign == 0
    assert m.state == State.DRIVING
