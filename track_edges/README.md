# Track edge detection from a single camera

Finds the left and right edge of a race track in the image of one colour camera and publishes them as points in metres for ROS 2 (Jazzy) consumers such as Nav2.

## How a frame is processed

1. Only the lower half of the image (the ground) is used.
2. The asphalt is flood-filled from the area just ahead of the car. Strong gradients, grass and very dark pixels stop the fill.
3. White markings are searched row by row. Brightness thresholds adapt to the asphalt of the current frame, and a marking has to be narrow and next to asphalt.
4. Pixels are projected onto the ground, assuming a flat road and a known camera height.
5. Points from consecutive rows are joined into continuous lines.
6. Each line is assigned to the left or right side: first by grass on one side of it, then by its position relative to the centre of the asphalt, finally by its position relative to the car.
7. Geometry checks smooth the lines and drop sharp bends, crossing edges and very short fragments.
8. A side guard hides a line that suddenly jumps to the opposite side.

The line memory then combines consecutive frames: it averages nearby measurements, keeps a missing point for a short time, compensates car motion when odometry is available and resets on video cuts.

## Nodes

| Node | Input | Output |
|---|---|---|
| `edge_detector_node.py` | `/image_raw`, `/camera_info` | `/track_edges` (PointCloud2), `/track_edges_image` (preview) |
| `line_memory_node.py` | `/track_edges`, `/image_raw`, `/odom` (optional) | `/track_edges_memory` (PointCloud2), `/track_edges_memory_overlay` (overlay), `/track_edges_memory_top_view` (top view) |
| `closed_branch_node.py` | `lines` (PointCloud2), `scan`, `odom` (optional) | `lines_filtered` (PointCloud2); drops edge points hidden behind a barrier and adds the barrier as an edge |

Cloud points are in `base_link`: x forward, y left, in metres. The field `side` is 1 for the left edge and -1 for the right one.

## Files

| File | Role |
|---|---|
| `edge_detector_node.py` | ROS 2 node of the detector |
| `edge_detection.py` | single-frame detection, steps 1 to 4 and 6 (no ROS) |
| `line_tracing.py` | joins points into continuous lines (step 5) |
| `geometry.py` | geometry checks, smoothing and side guard (steps 7 and 8) |
| `point_densify.py` | adds points every 10 cm so Nav2 sees a continuous boundary |
| `line_memory_node.py` | ROS 2 node of the line memory |
| `line_memory.py` | memory logic (no ROS) |
| `closed_branch_node.py` | ROS 2 node of the closed branch monitor (not yet run on ROS) |
| `closed_branch.py` | closed branch logic (no ROS) |
| `tests/test_closed_branch.py` | checks the closed branch logic for both turn directions |
| `tests/video_publisher.py` | stands in for a camera by publishing a video file |
| `tests/label_edges.py` | manual labelling of the true edges |
| `tests/evaluate.py` | precision, recall and error against the labels |
| `tests/test_straight_ground_truth.json` | labels for 40 frames of one recording |

Test videos are not included.

## Limitations

- A wrong camera height or pitch badly distorts distances.
- With the car off the track the side of a line is often wrong.
- On the 40 labelled frames, 94% of detected points lie within 1 m of the true line and about 50% of the line is found.
