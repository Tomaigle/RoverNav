# The detectors assume a level camera without distortion that looks along the car (x forward).
# LevelCamera turns the image of the real, tilted camera into the image of such a camera.
import math

import cv2
import numpy as np

# optical frame (z forward, x right, y down) of a level camera, seen from base_link (x forward, y left, z up)
BASE_FROM_LEVEL = np.array(((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)))


class LevelCamera:
    def __init__(self, width, height, k, d, rotation, position, ground_z=0.0):
        """Take k, d from CameraInfo; rotation and position of the optical frame in base_link."""
        focal = k[0, 0]
        self.k = np.array(
            ((focal, 0.0, width / 2), (0.0, focal, height / 2), (0.0, 0.0, 1.0))
        )
        self.hfov = 2 * math.atan(width / 2 / focal)
        self.forward, self.left = float(position[0]), float(position[1])
        self.height = float(position[2]) - ground_z
        level_from_camera = BASE_FROM_LEVEL.T @ rotation
        self.maps = cv2.initUndistortRectifyMap(
            k,
            d if len(d) else None,
            level_from_camera,
            self.k,
            (width, height),
            cv2.CV_16SC2,
        )

    def level(self, bgr):
        return cv2.remap(bgr, *self.maps, cv2.INTER_LINEAR)
