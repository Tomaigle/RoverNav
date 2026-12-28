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


def test_stop_triggers_waiting_and_blocks_target():
    m = Mission()
    m.stop_duration = 5.0

    m.trigger_stop(0, 10.0)
    assert m.state == State.WAITING
    assert m.update(T, 14.9).target is None
    assert m.state == State.WAITING

    assert m.update(T, 15.0).target == T
    assert m.state == State.DRIVING


def test_retrigger_same_sign_does_not_extend():
    m = Mission()
    m.stop_duration = 5.0

    m.trigger_stop(0, 10.0)
    until = m.stop_until
    m.trigger_stop(0, 12.0)
    assert m.stop_until == until


def test_different_sign_resets_stop_timer():
    m = Mission()
    m.stop_duration = 5.0

    m.trigger_stop(0, 10.0)
    m.trigger_stop(1, 12.0)
    assert m.active_sign_idx == 1
    assert m.stop_until == 17.0
