import math

import numpy as np
import pytest
from rover_perception.track_edges.level_camera import BASE_FROM_LEVEL, LevelCamera

K = np.array(((300.0, 0, 320), (0, 300.0, 200), (0, 0, 1)))


def pitched_down(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, 0, s), (0, 1, 0), (-s, 0, c))) @ BASE_FROM_LEVEL


def pixel(k, rotation, position, point):
    ray = k @ rotation.T @ (np.array(point) - position)
    return ray[:2] / ray[2]


@pytest.mark.parametrize("pitch", [0.0, 0.2618])
def test_ground_point_distance_after_levelling(pitch):
    position = np.array((0.122, 0.0, 0.441))
    camera = LevelCamera(
        640, 400, K, np.zeros(5), pitched_down(pitch), position, ground_z=-0.0365
    )
    u, v = pixel(K, pitched_down(pitch), position, (1.322, 0.1, -0.0365))
    image = np.zeros((400, 640, 3), np.uint8)
    image[round(v) - 2 : round(v) + 3, round(u) - 2 : round(u) + 3] = 255

    rows, columns = np.nonzero(camera.level(image)[:, :, 0] > 100)

    x = camera.k[0, 0] * camera.height / (rows.mean() - 200)
    y = (320 - columns.mean()) * x / camera.k[0, 0]
    assert camera.height == pytest.approx(0.4775)
    assert x == pytest.approx(1.2, abs=0.02)
    assert y == pytest.approx(0.1, abs=0.02)
