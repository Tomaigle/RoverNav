import numpy as np
import pytest
from rover_perception.track_edges.closed_branch import ClosedBranchMonitor


def barrier_across_exit(side):
    return np.column_stack((np.full(9, 8.0), -side * np.linspace(2.0, 6.0, 9)))


@pytest.mark.parametrize("side", [1, -1])
def test_exit_behind_barrier_is_hidden(side):
    # straight main edge at y = 5, the edge of an exit leaves to the other side
    xs = np.arange(2.0, 15.0, 0.5)
    main = np.column_stack((xs, np.full(len(xs), 5.0 * side)))
    far = xs[xs > 9]
    branch = np.column_stack((far, -side * (far - 5.0)))
    monitor = ClosedBranchMonitor()
    monitor.observe(0.0, barrier_across_exit(side))

    visible, barrier = monitor.visible(np.concatenate((main, branch)))

    assert visible[: len(main)].all()
    assert not visible[len(main) :].all()
    assert len(barrier) == 9


@pytest.mark.parametrize("side", [1, -1])
def test_barrier_moves_with_car_and_expires(side):
    monitor = ClosedBranchMonitor()
    monitor.observe(0.0, barrier_across_exit(side))
    monitor.move(3.0, 0.0)
    monitor.observe(1.0, np.empty((0, 2)))
    assert len(monitor.points) == 9
    assert monitor.points[:, 0] == pytest.approx(5.0)

    monitor.observe(10.0, np.empty((0, 2)))
    assert not len(monitor.points)


def test_no_barrier_keeps_everything():
    visible, barrier = ClosedBranchMonitor().visible(np.ones((4, 2)))
    assert visible.all()
    assert not len(barrier)
