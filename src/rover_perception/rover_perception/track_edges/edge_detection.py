# Track outline from a single colour camera: left and right edge points in metres (x forward, y left).
# Usage: left, right = detect_edges(bgr)   or   python3 -m rover_perception.track_edges.edge_detection video.mp4 [output.mp4]
import math
import sys
import cv2
import numpy as np
from rover_perception.track_edges import geometry
from rover_perception.track_edges.line_tracing import trace_lines

HFOV = 1.66            # rad, horizontal field of view of the camera
CAMERA_HEIGHT = 0.57   # m
X_MIN, X_MAX = 1.5, 15.0
WHITE_TOPHAT, WHITE_MAX_SATURATION, WHITE_MIN_VALUE = 28, 60, 90
ASPHALT_SATURATION_RANGE = (45, 110)  # range of the saturation threshold next to a white line, picked per image
FLOOD_TOLERANCE = 2    # allowed brightness/colour difference between neighbouring asphalt pixels
GREEN_MARGIN = 7       # this much greener (Lab a axis) than the asphalt ahead means grass
DARK_LIMIT = 30        # darker pixels are the car body and video borders, not road


def segment_road(lower_half, saturation, value):
    # asphalt is flood-filled from the area ahead of the car while the image changes smoothly; gradients stop it
    height, width = value.shape
    seed_area = (slice(int(0.15 * height), int(0.4 * height)), slice(int(0.4 * width), int(0.6 * width)))
    low, high = ASPHALT_SATURATION_RANGE
    asphalt_saturation = min(high, max(low, float(np.median(saturation[seed_area])) + 18))
    blurred = cv2.medianBlur(lower_half, 5)
    green_red = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)[:, :, 1].astype(np.int16)
    mask = np.zeros((height + 2, width + 2), np.uint8)
    mask[1:-1, 1:-1][(blurred.max(2) <= DARK_LIMIT) | (green_red < np.median(green_red[seed_area]) - GREEN_MARGIN)] = 1
    for y in range(seed_area[0].start, seed_area[0].stop, 12):
        for x in range(seed_area[1].start, seed_area[1].stop, 20):
            if not mask[y + 1, x + 1]:
                cv2.floodFill(blurred, mask, (x, y), 0, (FLOOD_TOLERANCE,) * 3, (FLOOD_TOLERANCE,) * 3,
                              4 | cv2.FLOODFILL_MASK_ONLY | (255 << 8))
    road = (mask[1:-1, 1:-1] == 255).astype(np.uint8)
    return cv2.dilate(road, np.ones((3, 9), np.uint8)) > 0, asphalt_saturation


def white_thresholds(value, road):
    # thresholds for this frame: how much contrast plain asphalt has (grain, glare) and how bright it is
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (int(value.shape[1] * 41 / 640) | 1, 1))
    tophat = cv2.morphologyEx(value, cv2.MORPH_TOPHAT, kernel)
    road_contrast = tophat[road]
    if road_contrast.size < 500:
        return tophat, WHITE_TOPHAT, WHITE_MIN_VALUE
    median = np.median(road_contrast)
    contrast_threshold = min(40, max(16, median + 4 * (np.percentile(road_contrast, 84) - median)))
    return tophat, contrast_threshold, min(WHITE_MIN_VALUE, float(np.median(value[road])) + 15)


def find_white_points(bgr, road, asphalt_saturation):
    height, width = bgr.shape[:2]
    focal = (width / 2) / math.tan(HFOV / 2)
    hsv = cv2.cvtColor(bgr[height // 2:], cv2.COLOR_BGR2HSV)
    saturation, value = hsv[:, :, 1], hsv[:, :, 2]
    tophat, contrast_threshold, value_threshold = white_thresholds(value, road)
    white = (tophat > contrast_threshold) & (saturation < WHITE_MAX_SATURATION) & (value > value_threshold)
    rows = []
    for image_y in range(height - 1, height // 2 + 5, -2):
        x = focal * CAMERA_HEIGHT / (image_y - height / 2)
        if not X_MIN <= x <= X_MAX:
            continue
        row = image_y - height // 2
        edges = np.flatnonzero(np.diff(np.concatenate(([0], white[row].view(np.int8), [0]))))
        side_offset = int(0.3 * focal / x) + 2
        lateral_positions = []
        for start, end in zip(edges[::2], edges[1::2]):
            before, after = max(0, start - side_offset), min(width - 1, end + side_offset)
            narrow = (end - start) * x / focal < 1.0
            next_to_asphalt = min(saturation[row, before], saturation[row, after]) < asphalt_saturation
            if narrow and next_to_asphalt and (road[row, before] or road[row, after]):
                lateral_positions.append((width / 2 - (start + end) / 2) * x / focal)
        rows.append((x, lateral_positions))
    return rows


def side_from_grass(line, grass):
    # grass on only one side of the line tells which edge it is; True left, False right, None unknown
    height, width = grass.shape
    focal = (width / 2) / math.tan(HFOV / 2)
    left_hits = right_hits = samples = 0
    for x, y in line:
        row = int(round(focal * CAMERA_HEIGHT / x))
        if not 0 <= row < height:
            continue
        # is there grass within 6 m on either side (the track is at least about 6 m wide)
        columns = [[int(width / 2 - focal * (y + direction * distance) / x) for distance in (0.8, 1.5, 2.5, 3.5, 6.0)]
                   for direction in (1, -1)]
        if not all(any(0 <= c < width for c in side) for side in columns):
            continue
        grass_left, grass_right = [any(0 <= c < width and grass[row, c] for c in side) for side in columns]
        left_hits += grass_left
        right_hits += grass_right
        samples += 1
    if samples >= 6:
        if left_hits > 0.6 * samples and right_hits < 0.1 * samples:
            return True
        if right_hits > 0.6 * samples and left_hits < 0.1 * samples:
            return False
    return None


def road_centreline(road):
    # middle of the asphalt ahead, row by row from the car outwards: points (x, y)
    height, width = road.shape
    focal = (width / 2) / math.tan(HFOV / 2)
    points, column = [], width // 2
    for x in geometry.GRID_X:
        row = int(round(focal * CAMERA_HEIGHT / x))
        if not 0 <= row < height:
            continue
        edges = np.flatnonzero(np.diff(np.r_[0, road[row].view(np.int8), 0]))
        if not len(edges):
            continue
        start, end = min(zip(edges[::2], edges[1::2]),
                         key=lambda run: 0 if run[0] <= column < run[1] else min(abs(run[0] - column), abs(run[1] - column)))
        column = (start + end) // 2
        points.append((x, (width / 2 - (start + end) / 2) * x / focal))
    return np.array(points).reshape(-1, 2)


def side_from_centreline(line, centreline, min_offset=1.5):
    # a line clearly left of the centreline is the left edge; True left, False right, None unknown
    if len(centreline) < 4:
        return None
    overlap = (line[:, 0] >= centreline[0, 0] - 0.5) & (line[:, 0] <= centreline[-1, 0] + 0.5)
    if overlap.sum() < 3:
        return None
    offset = np.median(line[overlap, 1] - np.interp(line[overlap, 0], centreline[:, 0], centreline[:, 1]))
    return None if abs(offset) < min_offset else bool(offset > 0)


def split_sides(rows, grass=None, centreline=None):
    # of all continuous lines, keep one point per row and side: the one closest to the road
    left, right = {}, {}
    for line in trace_lines(rows):
        if len(line) < 5 or line[-1, 0] - line[0, 0] < 2.0:
            continue
        # side: grass first (works with the car off the edge), then the centreline, finally position vs the car
        is_left = None if grass is None else side_from_grass(line, grass)
        if is_left is None and centreline is not None:
            is_left = side_from_centreline(line, centreline)
        if is_left is None:
            is_left = line[:4, 1].mean() > 0
        side, closer = (left, min) if is_left else (right, max)
        for x, y in line:
            side[x] = closer(y, side.get(x, y))
    return tuple(np.array(sorted(side.items()), np.float32).reshape(-1, 2) for side in (left, right))


def detect_edges(bgr, max_slope=1.0, min_separation=4.0, sides_from_centreline=True):
    lower_half = bgr[bgr.shape[0] // 2:]
    hsv = cv2.cvtColor(lower_half, cv2.COLOR_BGR2HSV)
    road, asphalt_saturation = segment_road(lower_half, hsv[:, :, 1], hsv[:, :, 2])
    grass = cv2.inRange(hsv, (25, 60, 35), (95, 255, 255)) > 0
    centreline = road_centreline(road) if sides_from_centreline else None
    lines = split_sides(find_white_points(bgr, road, asphalt_saturation), grass, centreline)
    # geometry checks: a boundary has no sharp bends and left stays left of right; 0 disables
    return geometry.filter_edges(*lines, max_slope, min_separation)


def draw_edges(bgr, left, right):
    height, width = bgr.shape[:2]
    focal = (width / 2) / math.tan(HFOV / 2)
    result = bgr.copy()
    for points, colour in ((left, (0, 255, 255)), (right, (255, 0, 255))):
        for x, y in points:
            pixel = (int(width / 2 - focal * y / x), int(height / 2 + focal * CAMERA_HEIGHT / x))
            cv2.circle(result, pixel, 3, colour, -1, cv2.LINE_AA)
    return result


if __name__ == "__main__":
    video = cv2.VideoCapture(sys.argv[1])
    writer = None
    while True:
        ok, frame = video.read()
        if not ok:
            break
        preview = draw_edges(frame, *detect_edges(frame))
        if len(sys.argv) > 2:
            if writer is None:
                size = (frame.shape[1], frame.shape[0])
                writer = cv2.VideoWriter(sys.argv[2], cv2.VideoWriter_fourcc(*"mp4v"), video.get(5) or 30, size)
            writer.write(preview)
        else:
            cv2.imshow("edges", preview)
            if cv2.waitKey(1) == 27:
                break
    if writer:
        writer.release()
