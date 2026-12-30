# Line continuity tracker on top of track_edges: the detector finds white points next to asphalt,
# the follower keeps only the line that continues the one it already follows (rejects envelopes and branches)
import cv2
from rover_perception.track_edges import edge_detection as detection


def detector_rows(bgr, p=None):
    lower = bgr[bgr.shape[0] // 2:]
    hsv = cv2.cvtColor(lower, cv2.COLOR_BGR2HSV)
    road, saturation = detection.segment_road(lower, hsv[:, :, 1], hsv[:, :, 2])
    return detection.find_white_points(bgr, road, saturation)
