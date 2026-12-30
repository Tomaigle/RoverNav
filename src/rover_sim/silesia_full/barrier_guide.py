# A long barrier that crosses the planned path closes a branch: the barrier itself is the track edge,
# so drive along it (works for branches leaving to either side). Points in the car frame: x forward, y left.
import numpy as np

MIN_LENGTH = 2.5      # m: shorter obstacles are boxes, left to obstacle avoidance
LINK = 1.2            # m: points closer than this belong to one barrier
CROSS = 2.5           # m: barrier this close to the planned path means the path is closed
CLEARANCE = 5.0       # m: distance kept from the barrier
ANGLE = 0.35          # rad: a barrier running along the path is just the track edge


def barriers(points):
    left = np.ones(len(points), bool)
    found = []
    while left.any():
        group = np.zeros(len(points), bool)
        group[np.flatnonzero(left)[0]] = True
        front = group.copy()
        while front.any():
            near = (((points[:, None] - points[front][None]) ** 2).sum(2) < LINK ** 2).any(1)
            front = near & left & ~group
            group |= front
        left &= ~group
        cluster = points[group]
        if len(cluster) >= 6:
            direction = np.linalg.svd(cluster - cluster.mean(0))[2][0]
            if np.ptp((cluster - cluster.mean(0)) @ direction) >= MIN_LENGTH:
                found.append(cluster)
    return found


def along(cluster, look):
    # point to drive to, and the direction of the edge: parallel to the barrier, on the car's side of it
    centre = cluster.mean(0)
    u = np.linalg.svd(cluster - centre)[2][0]
    if u[0] < 0:
        u = -u
    n = np.array((-u[1], u[0]))
    if n @ -centre < 0:
        n = -n
    foot = centre + n * CLEARANCE                     # a point of the line we want to drive on
    foot = foot + u * (-foot @ u)                     # closest to the car
    return foot + u * look, u, foot


def closing(cluster_list, path, slope):
    # the barrier that crosses path(x) at an angle ahead of the car, if any
    for c in sorted(cluster_list, key=lambda c: c[:, 0].min()):
        near = c[(c[:, 0] > 1.0) & (c[:, 0] < 12.0)]
        near = near[np.abs(near[:, 1] - path(near[:, 0])) < CROSS]
        if len(near):
            u = np.linalg.svd(c - c.mean(0))[2][0]
            angle = abs(np.arctan(u[1] / (u[0] if abs(u[0]) > 1e-6 else 1e-6)) - np.arctan(slope(near[:, 0].mean())))
            if min(angle, np.pi - angle) > ANGLE:
                return c
    return None
