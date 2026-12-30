# STOP sign: yellow board -> YOLOX-nano confirms "stop sign" -> the orange stop line gives the distance.
import cv2
import numpy as np

SIZE, STOP_CLASS = 416, 11


class Yolox:
    def __init__(self, path, min_score):
        self.net, self.min_score = cv2.dnn.readNetFromONNX(path), min_score

    def stop_sign_score(self, bgr):
        self.net.setInput(bgr.transpose(2, 0, 1)[None].astype(np.float32))
        out = self.net.forward()[0]
        score = float((out[:, 4] * out[:, 5 + STOP_CLASS]).max())
        return score if score >= self.min_score else None


def find_sign(model, bgr, min_area):
    """Return the score of the STOP sign seen in the image, or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (18, 150, 80), (35, 255, 255))
    n, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    blobs = [
        k
        for k in range(1, n)
        if stats[k, 4] > min_area and 0.6 < stats[k, 2] / stats[k, 3] < 1.6
    ]
    for k in sorted(blobs, key=lambda k: -stats[k, 4])[:2]:
        # the network is sensitive to how much of the crop the board fills, so a few crop sizes are tried
        for zoom in (3, 4, 6):
            side = int(max(24, zoom * stats[k, 2]))
            x0, y0 = (
                int(max(0, centres[k][0] - side / 2)),
                int(max(0, centres[k][1] - side / 2)),
            )
            crop = cv2.resize(
                bgr[y0 : y0 + side, x0 : x0 + side],
                (SIZE, SIZE),
                interpolation=cv2.INTER_CUBIC,
            )
            score = model.stop_sign_score(crop)
            if score is not None:
                return score
    return None


def orange_line(level, k, camera_height, track_width):
    """Return the distance from the camera to the orange stop line in a level image, or None."""
    focal, horizon = k[1, 1], k[1, 2]
    first = int(horizon) + 6
    hsv = cv2.cvtColor(level[first:], cv2.COLOR_BGR2HSV)
    mask = (
        (hsv[:, :, 0] >= 6)
        & (hsv[:, :, 0] <= 24)
        & (hsv[:, :, 1] > 120)
        & (hsv[:, :, 2] > 70)
    )
    count = mask.sum(1)
    distance = focal * camera_height / (np.arange(first, level.shape[0]) - horizon)
    # the line crosses the whole track, so its expected width in pixels depends on the distance
    rows = np.flatnonzero(
        count > np.maximum(40, 0.5 * track_width * k[0, 0] / distance)
    )
    return float(distance[rows[np.argmax(count[rows])]]) if len(rows) else None


class StopLineFinder:
    # The board leaves the image before the line does, so a seen board is remembered for `memory` seconds.
    def __init__(self, model, min_area=20, max_distance=2.5, memory=4.0):
        self.model, self.min_area, self.max_distance, self.memory = (
            model,
            min_area,
            max_distance,
            memory,
        )
        self.seen_at = None

    def update(self, now, bgr, level_camera, track_width):
        """Return (distance from the camera to the stop line, score) or None."""
        score = find_sign(self.model, bgr, self.min_area)
        if score is not None:
            self.seen_at = now
        if self.seen_at is None or not 0 <= now - self.seen_at < self.memory:
            return None
        line = orange_line(
            level_camera.level(bgr), level_camera.k, level_camera.height, track_width
        )
        if line is None or line > self.max_distance:
            return None
        return line, 0.5 if score is None else score
