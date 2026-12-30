import math
import numpy as np


def densify(points, step=0.1, max_gap=4.0):
    # Nav2 needs a continuous wall: a point every 10 cm, without bridging gaps longer than max_gap
    result = [points[:1]]
    for a, b in zip(points[:-1], points[1:]):
        distance = float(np.hypot(*(b - a)))
        count = max(1, math.ceil(distance / step)) if distance <= max_gap else 1
        result.append(a + (b - a) * (np.arange(1, count + 1, dtype=np.float32) / count)[:, None])
    return np.vstack(result)
