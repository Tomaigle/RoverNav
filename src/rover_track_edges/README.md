# rover_track_edges

Camera track edges and STOP sign for the rover navigation stack.

| Node | Input | Output |
| --- | --- | --- |
| `edge_detector` | camera | `edges/raw` |
| `line_memory` | `edges/raw`, `/odom` | `edges/memory` |
| `closed_branch_monitor` | `edges/memory`, `/scan`, `/odom` | `/lines/points` (read by `lane_goal` and Nav2) |
| `stop_sign_detector` | camera | `signs/detections` (read by `lane_goal`) |

Use: add `mode:=track lines_source:=edges signs_source:=camera` to the simulation or bringup launch. Camera pose and thresholds are in `config/rc_track_edges.yaml`.

`edge_detection.py`, `geometry.py`, `line_tracing.py`, `point_densify.py`, `line_memory.py`, `closed_branch.py` and the three `*_node.py` files next to them are copies of `track_edges/`; change them there and copy. `yolox_nano.onnx` is the YOLOX-nano model from Megvii (Apache License 2.0).
