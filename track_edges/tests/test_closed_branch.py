import os
import sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from closed_branch import ClosedBranchMonitor

# straight left edge at y=5, a branch edge leaving to the right (and mirrored), a barrier across its mouth
for side in (1, -1):
    xs = np.arange(2.0, 15.0, 0.5)
    main = np.column_stack((xs, np.full(len(xs), 5.0 * side)))
    branch = np.column_stack((xs[xs > 9], -side * (xs[xs > 9] - 5.0)))
    barrier = np.column_stack((np.full(9, 8.0), -side * np.linspace(2.0, 6.0, 9)))
    m = ClosedBranchMonitor()
    m.observe(0.0, barrier)
    visible, edge = m.filter(np.concatenate((main, branch)))
    assert len(edge) == 9
    assert np.isclose(visible[:, 1], 5.0 * side).sum() == len(main), "main edge must stay"
    hidden_branch = len(branch) - (~np.isclose(visible[:, 1], 5.0 * side)).sum()
    assert hidden_branch > 0, "branch points behind the barrier must be dropped"
    m.move(3.0, 0.0)
    m.observe(1.0, np.empty((0, 2)))
    assert len(m.points) == 9 and np.isclose(m.points[:, 0], 5.0).all(), "barrier remembered and moved with the car"
    m.observe(10.0, np.empty((0, 2)))
    assert not len(m.points), "old barrier forgotten"
    print("ok, side", side, "hidden", hidden_branch, "of", len(branch))
