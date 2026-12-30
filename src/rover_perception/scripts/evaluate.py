# Edge detection evaluation against manual ground truth: precision, recall and error in metres.
# Usage (workspace sourced): python3 evaluate.py test_straight.mp4 [ground_truth.json]
import json
import math
import os
import sys
import cv2
import numpy as np
from rover_perception.track_edges import edge_detection as detection
from rover_perception.track_edges.point_densify import densify

HERE = os.path.dirname(os.path.abspath(__file__))

MATCH_DISTANCE = 0.5  # m
SIDES = ("left", "right")


def to_ground(pixels, width, height):
    focal = (width / 2) / math.tan(detection.HFOV / 2)
    pixels = np.array(pixels, float)
    pieces = [pixels[:1]]
    for a, b in zip(pixels[:-1], pixels[1:]):
        count = max(1, int(np.hypot(*(b - a))))
        pieces.append(a + (b - a) * (np.arange(1, count + 1) / count)[:, None])
    pixels = np.vstack(pieces)
    pixels = pixels[pixels[:, 1] > height / 2 + 1]
    x = focal * detection.CAMERA_HEIGHT / (pixels[:, 1] - height / 2)
    ground = np.stack([x, (width / 2 - pixels[:, 0]) * x / focal], 1)
    return ground[(ground[:, 0] >= detection.X_MIN) & (ground[:, 0] <= detection.X_MAX)]


def nearest_distance(a, b):
    if not len(a):
        return np.zeros(0)
    if not len(b):
        return np.full(len(a), np.inf)
    return np.sqrt(((a[:, None] - b[None]) ** 2).sum(2)).min(1)


detection.CAMERA_HEIGHT = 1.0
if len(sys.argv) < 2:
    sys.exit("usage: evaluate.py video.mp4 [ground_truth.json]")
video_path = sys.argv[1]
truth_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "test_straight_ground_truth.json")
ground_truth = json.load(open(truth_path))
video = cv2.VideoCapture(video_path)
frames = []
while True:
    ok, frame = video.read()
    if not ok:
        break
    frames.append(frame)

stats = {s: {"hits": 0, "detected": 0, "covered": 0, "truth": 0, "errors": [], "wrong_side": 0, "good": 0, "visible": 0}
         for s in SIDES}
for number, labels in ground_truth.items():
    frame = frames[int(number)]
    height, width = frame.shape[:2]
    detected = dict(zip(SIDES, detection.detect_edges(frame)))
    truth = {s: to_ground(labels[s], width, height) if len(labels[s]) > 1 else np.zeros((0, 2)) for s in SIDES}
    for side, other in zip(SIDES, SIDES[::-1]):
        points = densify(detected[side]) if len(detected[side]) else detected[side]
        result = stats[side]
        errors = nearest_distance(points, truth[side])
        result["hits"] += int((errors <= MATCH_DISTANCE).sum())
        result["detected"] += len(errors)
        result["errors"] += list(errors[errors <= MATCH_DISTANCE])
        result["wrong_side"] += int(((errors > MATCH_DISTANCE) & (nearest_distance(points, truth[other]) <= MATCH_DISTANCE)).sum())
        samples = []
        for p in truth[side]:
            if not samples or np.hypot(*(p - samples[-1])) >= 0.25:
                samples.append(p)
        samples = np.array(samples).reshape(-1, 2)
        result["covered"] += int((nearest_distance(samples, points) <= MATCH_DISTANCE).sum())
        result["truth"] += len(samples)
        if len(samples):
            result["visible"] += 1
            result["good"] += int((errors <= MATCH_DISTANCE).sum() >= 5)
for side in SIDES:
    result = stats[side]
    median_error = np.median(result["errors"]) if result["errors"] else float("nan")
    print(f"{side:5s}  precision {100 * result['hits'] / max(1, result['detected']):3.0f}%  "
          f"recall {100 * result['covered'] / max(1, result['truth']):3.0f}%  median error {median_error:.2f} m  "
          f"frames with a good line {result['good']}/{result['visible']}  "
          f"wrong side {100 * result['wrong_side'] / max(1, result['detected']):.0f}%")
