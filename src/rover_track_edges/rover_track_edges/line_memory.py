# Line memory: edges from consecutive frames -> more stable edges. No ROS, so it can be tested offline.
import math
import numpy as np
from geometry import GRID_X, resample, smooth, keep_longest_section, enforce_separation, to_points


class LineMemory:
    def __init__(self, hold_time=0.5, new_weight=0.5, gate=0.8, smoothing=True, max_slope=1.0, min_separation=4.0):
        # hold_time: seconds an unseen point is kept; new_weight: share of the new measurement
        # gate: a difference above this many metres means the new measurement is taken without averaging
        self.hold_time, self.new_weight, self.gate = hold_time, new_weight, gate
        self.smoothing = smoothing
        self.max_slope, self.min_separation = max_slope, min_separation
        self.reset()

    def reset(self):
        self.lateral = [np.full(len(GRID_X), np.nan) for _ in range(2)]
        self.age = [np.zeros(len(GRID_X)) for _ in range(2)]

    def shift(self, dx, dy, dyaw):
        # car motion since the previous frame (in the previous pose frame): move old points to the new frame
        cos, sin = math.cos(dyaw), math.sin(dyaw)
        for i in range(2):
            valid = ~np.isnan(self.lateral[i])
            if valid.sum() < 2:
                continue
            x, y = GRID_X[valid] - dx, self.lateral[i][valid] - dy
            new_x, new_y = cos * x + sin * y, -sin * x + cos * y
            order = np.argsort(new_x)
            moved = resample(np.stack([new_x[order], new_y[order]], 1))
            moved_age = np.interp(GRID_X, new_x[order], self.age[i][valid][order])
            self.lateral[i], self.age[i] = moved, moved_age

    def update(self, left, right, dt, motion=None):
        if motion is not None:
            self.shift(*motion)
        result = []
        for i, points in enumerate((left, right)):
            new, old = resample(np.asarray(points, float).reshape(-1, 2)), self.lateral[i]
            seen, known = ~np.isnan(new), ~np.isnan(old)
            close = seen & known & (np.abs(np.nan_to_num(new - old)) < self.gate)
            merged = np.where(seen, new, old)
            merged[close] = self.new_weight * new[close] + (1 - self.new_weight) * old[close]
            age = np.where(seen, 0.0, self.age[i] + dt)
            merged[age > self.hold_time] = np.nan
            self.lateral[i], self.age[i] = merged, age
            if self.smoothing:
                merged = smooth(merged)  # output only, the memory keeps raw values
            result.append(merged)
        # geometry checks, also on the output only; 0 disables
        if self.max_slope > 0:
            result = [keep_longest_section(side, self.max_slope) for side in result]
        if self.min_separation > 0:
            result = enforce_separation(*result, self.min_separation)
        return tuple(to_points(side) for side in result)


def is_scene_cut(previous, thumbnail, threshold=15.0):
    # a jump in the image (new shot in an edited video) -> the memory has to be cleared
    return previous is not None and float(np.abs(thumbnail - previous).mean()) > threshold
