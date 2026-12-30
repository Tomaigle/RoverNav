# new line follower: track_edges detection + follow2 continuity tracking, memory, fit and steering
import numpy as np
import algo
import follow2
from rover_perception.track_edges import edge_detection as detection
import barrier_guide
from lane_tracker import detector_rows

algo._cand = detector_rows     # algo.candidates still adds depth obstacles on top of these rows


class Driver(follow2.Driver):
    def __init__(self, p=follow2.P):
        super().__init__(p)
        detection.HFOV = follow2.HFOV     # same camera as the rest of the program (127 deg in the simulation)
        self.left = self.right = np.empty((0, 2))
        self.barrier = np.empty((0, 2))          # long barriers seen now: not for obstacle avoidance

    def frame(self, t, bgr):
        super().frame(t, bgr)
        self.follow_barrier(t)
        near = self.mem[self.mem[:, 0] > 1.0] if len(self.mem) else self.mem
        self.left = near                                            # for the preview: followed edge
        self.right = near - (0.0, self.lane.width) if len(near) else near

    def follow_barrier(self, t):
        p = self.p
        points = algo.Ctx.pts - (algo.CAMX, 0.0) if len(algo.Ctx.pts) else np.empty((0, 2))
        found = barrier_guide.barriers(points)
        self.barrier = np.concatenate(found) + (algo.CAMX, 0.0) if found else np.empty((0, 2))
        cluster = barrier_guide.closing(found, lambda x: np.polyval(self.coef, x) - p.offset,
                                        lambda x: np.polyval(np.polyder(self.coef), x))
        if cluster is None:
            return
        target, u, foot = barrier_guide.along(cluster, p.look)
        x, y = target
        k = max(-1 / p.r_min, min(1 / p.r_min, 2 * y / max(x * x + y * y, 0.1)))
        self.cmd = (self.cmd_speed(k), -self.cmd_speed(k) * k)
        # remember the edge implied by the barrier, so line tracking continues on the matching line
        left = foot + np.array((-u[1], u[0])) * p.offset + u * np.arange(0.0, 14.0, 0.5)[:, None]
        left = left[left[:, 0] > 1.0]
        if len(left) >= 6:
            self.mem = left
            self.fit()
            self.lane.last = t

    def cmd_speed(self, k):
        p = self.p
        return max(p.v_min, min(p.v_max, np.sqrt(p.a_lat / max(abs(k), 1e-3))))


import os
for key, value in os.environ.items():       # parameter sweep: P_skok_n=40 etc.
    if key.startswith("P_"):
        setattr(follow2.P, key[2:], float(value))
