# Shared operations on an edge line: resampling, smoothing and sanity checks (used by detector and memory).
import numpy as np

GRID_X = np.arange(1.5, 15.01, 0.25)  # distances ahead at which every line is sampled [m]


def resample(points, max_gap=2.5):
    # lateral position of the line at GRID_X; gaps longer than max_gap stay empty (NaN)
    lateral = np.full(len(GRID_X), np.nan)
    if len(points) < 2:
        return lateral
    points = points[np.argsort(points[:, 0])]
    for (x1, y1), (x2, y2) in zip(points[:-1], points[1:]):
        if 0 < x2 - x1 <= max_gap:
            inside = (GRID_X >= x1 - 0.13) & (GRID_X <= x2 + 0.13)
            lateral[inside] = y1 + (y2 - y1) * np.clip((GRID_X[inside] - x1) / (x2 - x1), 0, 1)
    return lateral


def to_points(lateral):
    valid = ~np.isnan(lateral)
    return np.stack([GRID_X[valid], lateral[valid]], 1).astype(np.float32)


def smooth(lateral, window=2):
    # median (single outliers), then mean (jagged edges); only within a continuous section
    result = lateral.copy()
    edges = np.flatnonzero(np.diff(np.r_[0, (~np.isnan(lateral)).astype(int), 0]))
    for start, end in zip(edges[::2], edges[1::2]):
        length = end - start
        if length < 4:
            continue
        padded = np.pad(lateral[start:end], window, mode="edge")
        median = np.array([np.median(padded[i:i + 2 * window + 1]) for i in range(length)])
        for i in range(length):
            half = min(window, i, length - 1 - i)
            result[start + i] = median[i - half:i + half + 1].mean()
    return result


def keep_longest_section(lateral, max_slope):
    # a track boundary does not turn sharply: cut where it jumps more than max_slope m sideways per 1 m ahead
    valid = np.flatnonzero(~np.isnan(lateral))
    if len(valid) < 2:
        return lateral
    cuts = np.flatnonzero(np.abs(np.diff(lateral[valid])) > max_slope * np.diff(GRID_X[valid])) + 1
    longest = max(np.split(valid, cuts), key=len)
    result = np.full(len(lateral), np.nan)
    result[longest] = lateral[longest]
    return result


def enforce_separation(left, right, min_separation):
    # the left edge must be at least min_separation metres left of the right one; otherwise drop the shorter
    too_close = left - right < min_separation  # NaN gives False
    if too_close.any():
        if (~np.isnan(left)).sum() >= (~np.isnan(right)).sum():
            right = np.where(too_close, np.nan, right)
        else:
            left = np.where(too_close, np.nan, left)
    return left, right


def filter_edges(left, right, max_slope=1.0, min_separation=4.0):
    # single-frame filter: raw points of both sides -> smoothed, without sharp bends and crossings
    sides = [smooth(resample(np.asarray(p, float).reshape(-1, 2))) for p in (left, right)]
    sides = enforce_separation(*[keep_longest_section(s, max_slope) for s in sides], min_separation)
    # a dot or two is not a line: a side with fewer than 4 points (about 1 m) is dropped
    sides = [s if (~np.isnan(s)).sum() >= 4 else np.full(len(GRID_X), np.nan) for s in sides]
    return tuple(to_points(s) for s in sides)


class SideGuard:
    # Stops a line from jumping between left and right from one frame to the next.
    # A line appearing where the other side was a moment ago is hidden for a few frames;
    # if the detector insists for more than `patience` frames, its decision is accepted.
    def __init__(self, keep_frames=3, patience=5, match_distance=0.7):
        self.keep_frames, self.patience, self.match_distance = keep_frames, patience, match_distance
        self.reset()

    def reset(self):
        self.last, self.age, self.disputes = [None, None], [0, 0], 0

    def _same_line(self, a, b):
        if b is None:
            return False
        common = ~np.isnan(a) & ~np.isnan(b)
        return common.sum() >= 4 and np.median(np.abs(a[common] - b[common])) < self.match_distance

    def update(self, left, right):
        sides = [resample(np.asarray(p, float).reshape(-1, 2)) for p in (left, right)]
        swapped = [self._same_line(sides[i], self.last[1 - i]) and not self._same_line(sides[i], self.last[i]) for i in range(2)]
        if any(swapped) and self.disputes < self.patience:
            self.disputes += 1
            sides = [np.full(len(GRID_X), np.nan) if bad else side for side, bad in zip(sides, swapped)]
        else:
            if any(swapped):
                self.last = [None, None]
            self.disputes = 0
        for i, side in enumerate(sides):
            if (~np.isnan(side)).sum() >= 4:
                self.last[i], self.age[i] = side, 0
            else:
                self.age[i] += 1
                if self.age[i] > self.keep_frames:
                    self.last[i] = None
        return tuple(to_points(side) for side in sides)
