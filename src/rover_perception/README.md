# rover_perception

Track lines and STOP signs from the camera, for `lane_goal` and Nav2.

## How the edge detector works

1. The image is undistorted and turned to a level view (camera pose from tf), then only the lower half (the ground) is used.
2. The asphalt is flood-filled from the area just ahead of the car. Strong gradients, grass and very dark pixels stop the fill.
3. White markings are searched row by row. Brightness thresholds adapt to the asphalt of the current frame, and a marking has to be narrow and next to asphalt.
4. Pixels are projected onto the ground, assuming a flat road and a known camera height.
5. Points from consecutive rows are joined into continuous lines.
6. Each line is assigned to the left or right side: first by grass on one side of it, then by its position relative to the centre of the asphalt, finally by its position relative to the car.
7. Geometry checks smooth the lines and drop sharp bends, crossing edges and very short fragments.
8. A side guard hides a line that suddenly jumps to the opposite side.

The line memory then combines consecutive frames: it averages nearby measurements, keeps a missing point for a short time and compensates car motion when odometry is available.

The closed branch monitor hides edges behind a barrier seen by the lidar and adds the barrier itself as an edge, so the rover does not follow the lines into a closed exit.

## Nodes

`lines_source` and `signs_source` (launch arguments, defaults per mode in `rover_bringup/config/modes.yaml`) choose which nodes publish `/lines/points` and `signs/detections`. `lane_goal` and Nav2 do not know the difference.

| Source | Node | Input | Output |
|---|---|---|---|
| `lines_source: color` | `line_detector` | camera | `/lines/points` |
| `lines_source: edges` | `edge_detector` | camera | `lines/raw`, `lines/image` (preview) |
| | `line_memory` | `lines/raw`, `/odom` | `lines/memory`, `lines/top_view` (preview) |
| | `closed_branch_monitor` | `lines/memory`, `/scan`, `/odom` | `/lines/points` |
| `signs_source: fake` | `fake_sign_detector` | `/ground_truth/odom` | `signs/detections` |
| `signs_source: camera` | `stop_sign_detector` | camera | `signs/detections` |

The camera is `/oak/rgb/image_raw` and `/oak/rgb/camera_info`. Camera and lidar poses come from tf, parameters from `rover_bringup/config/rc_rover.yaml`. The field `side` of the edge clouds is 1 for the left edge, -1 for the right one and 0 for a barrier.

## Running

```bash
MODE=track_edges src/rover_bringup/scripts/sim.sh start silesia_rc_closed
```

`MODE=detect_edges` starts the detectors without Nav2. The camera STOP detector needs a yellow board with a STOP sign and an orange line across the track, so use it in the `silesia_rc_*` worlds; `donkey_track` has plain red pillars and works with `signs_source:=fake`.

## Files

| Path | Role |
|---|---|
| `rover_perception/*.py` | ROS nodes, `node_tools.py` holds their shared parts |
| `rover_perception/track_edges/` | the logic, without ROS |
| `models/yolox_nano.onnx` | YOLOX-nano from Megvii (Apache License 2.0), confirms the STOP sign |
| `scripts/video_publisher.py` | plays a video file as the OAK camera |
| `scripts/label_edges.py`, `scripts/evaluate.py` | manual labels and precision, recall and error against them |

Test videos are not included.

## Limitations

- A wrong camera height or pitch badly distorts distances.
- With the car off the track the side of a line is often wrong.
- On the 40 labelled frames, 94% of detected points lie within 1 m of the true line and about 50% of the line is found.
