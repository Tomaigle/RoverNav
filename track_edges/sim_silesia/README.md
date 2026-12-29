# Silesia Ring simulation for the edge detector

A Gazebo Harmonic world of the track with a simple full-size car. It drives a full lap using only the camera and the edge detector from the parent directory. There is no ROS and no autopilot: the script moves the car itself and reads the simulated sensors (RGB-D camera, lidar).

## Requirements

Ubuntu 24.04 with ROS 2 Jazzy and `ros-jazzy-ros-gz` (for Gazebo and its Python bindings), `python3-numpy`, `python3-opencv`, `ffmpeg` (optional, for recordings). The behaviour tree mode (`--tryb drzewo`) also needs `ros-jazzy-py-trees`.

## Running

Source ROS first (`source /opt/ros/jazzy/setup.bash`), then from this directory:

```bash
bash run.sh --swiat wyjazdy --gui --realny-czas
bash run.sh --swiat brak --gui --realny-czas
```

`wyjazdy` has barriers across the track exits, `brak` leaves them open. The browser preview is at http://localhost:8766. `bash run.sh --help` lists all options (the script is in Polish).

## Known results

One lap with barriers: no line crossings, one box hit near the start. With open exits the car still leaves the track in two places.

`yolox_nano.onnx` is the YOLOX-nano model from Megvii (Apache License 2.0), used for the STOP sign.
