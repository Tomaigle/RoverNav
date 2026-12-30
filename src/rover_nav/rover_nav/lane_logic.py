import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Target:
    x: float
    y: float
    heading: float


# Black magic vodoo watching the point cloud and determining next goal with heading
# only god and claude knew what is happening, pretty sure now it's down to god
def walk_lane(pts, lookahead, half_width, step, slab):
    """
    Vodoo is walking along the lane from the rover in step increments until lookahead param.

    At each calculate the point in the middle of lanes or half_width from one if onyl
    one is detected. Pts are in base_link. Heading is direction from last point to new.
    """
    # TODO: rewrite this so it doesnt look like homeless guy on crack wrote this
    pos = np.zeros(2)
    heading = 0.0
    travelled = 0.0
    last_seen = 0.0

    while travelled < lookahead - 1e-6:
        fwd = np.array([math.cos(heading), math.sin(heading)])
        left = np.array([-fwd[1], fwd[0]])
        ahead = pos + step * fwd
        rel = pts - ahead
        along, side = rel @ fwd, rel @ left
        near = side[(np.abs(along) < slab) & (np.abs(side) < 2 * half_width)]
        l_hits, r_hits = near[near > 0], near[near <= 0]
        shift = None

        if len(l_hits) and len(r_hits):
            l, r = l_hits.min(), r_hits.max()
            if 1.4 * half_width < l - r < 2.6 * half_width:
                half_width = 0.8 * half_width + 0.2 * (l - r) / 2
                shift = (l + r) / 2

        if shift is None and (len(l_hits) or len(r_hits)):
            if len(l_hits) and (not len(r_hits) or l_hits.min() < -r_hits.max()):
                shift = l_hits.min() - half_width
            else:
                shift = r_hits.max() + half_width

        new = ahead

        if shift is not None:
            new = ahead + np.clip(shift, -0.6 * step, 0.6 * step) * left
            last_seen = travelled
        elif travelled - last_seen > 0.75:
            break

        d = new - pos
        heading = math.atan2(d[1], d[0])
        travelled += step
        pos = new

    if last_seen < 0.5:
        return None

    return float(pos[0]), float(pos[1]), heading, half_width


class LaneFollower:
    def __init__(self, width, lookahead) -> None:
        self.half_width = width / 2.0
        self.lookahead = lookahead

    def update(self, pts) -> Target | None:
        result = walk_lane(pts, self.lookahead, self.half_width, step=0.25, slab=0.15)

        if result is None:
            return None

        x, y, heading, _ = result

        return Target(x, y, heading)
