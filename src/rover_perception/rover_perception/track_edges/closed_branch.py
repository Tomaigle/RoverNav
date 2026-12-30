# Closed branch monitor (no ROS): a barrier closes a branch of the track.
# Line points hidden behind a barrier are dropped and the barrier itself is added as a track edge,
# so whatever follows the edges takes the free passage, whichever way the track turns.
# All points are (N, 2) in the car frame: x forward, y left, metres. move() keeps barriers seen earlier.
import math
import numpy as np


class ClosedBranchMonitor:
    def __init__(self, keep_s=4.0, cell=0.25, angle=0.03, margin=0.6):
        self.keep_s, self.cell, self.angle, self.margin = keep_s, cell, angle, margin
        self.points = np.empty((0, 3))        # x, y, time seen

    def move(self, distance, yaw):
        # the car drove `distance` m forward and turned `yaw` rad to the left since the last call
        if len(self.points):
            x, y = self.points[:, 0] - distance, self.points[:, 1].copy()
            c, s = math.cos(yaw), math.sin(yaw)
            self.points[:, 0], self.points[:, 1] = c * x + s * y, -s * x + c * y

    def observe(self, t, obstacles):
        old = self.points[(t - self.points[:, 2] < self.keep_s) & (self.points[:, 0] > -1.0)]
        new = np.column_stack((obstacles, np.full(len(obstacles), t))) if len(obstacles) else np.empty((0, 3))
        merged = np.concatenate((new, old))
        if len(merged):
            _, first = np.unique(np.floor(merged[:, :2] / self.cell), axis=0, return_index=True)
            merged = merged[first]
        self.points = merged

    def visible(self, line_points):
        # returns (mask of the visible line points, barrier points)
        barrier = self.points[:, :2]
        if not len(barrier) or not len(line_points):
            return np.ones(len(line_points), bool), barrier
        ba, br = np.arctan2(barrier[:, 1], barrier[:, 0]), np.hypot(barrier[:, 0], barrier[:, 1])
        la, lr = np.arctan2(line_points[:, 1], line_points[:, 0]), np.hypot(line_points[:, 0], line_points[:, 1])
        hidden = ((np.abs(la[:, None] - ba[None]) < self.angle) & (lr[:, None] > br[None] + self.margin)).any(1)
        return ~hidden, barrier
