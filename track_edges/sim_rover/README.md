# Edge detector on the RC rover

The Silesia track scaled down to the `donkey_ardu` rover from `rover_sim` (branch `dev`), with the edge detector from the parent directory publishing `lines/points` in place of `line_detector`.

Status: world and detection checked in Gazebo. The full stack (ArduPilot SITL, MAVROS, Nav2, `lane_goal`) was run with this detector and the rover started driving (about 3 m, with stops and reversing) in `silesia_rc_closed`. A full lap has NOT been verified: the test machine was too slow.

## Running

Build the world into the `rover_sim` sources and rebuild the workspace:

```bash
python3 make_rc_world.py <workspace>/src/rover_sim
```

Start the simulation without the original line detector and lane goal:

```bash
bash <workspace>/src/rover_bringup/scripts/sim.sh start silesia_rc_closed lines:=false lane_goal:=false
```

In a second terminal start the edge detector:

```bash
python3 rc_edge_node.py --ros-args -p use_sim_time:=true -r image:=/oak/rgb/image_raw -r camera_info:=/oak/rgb/camera_info -r track_edges:=lines/points
```

In a third terminal start the lane follower:

```bash
B=$(ros2 pkg prefix rover_bringup)/share/rover_bringup
ros2 run rover_nav lane_goal --ros-args --params-file $B/config/rc_rover.yaml -p use_sim_time:=true -p behavior_tree:=$B/behavior_trees/rolling_goal.xml
```

Set GUIDED and arm:

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: GUIDED}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

`silesia_rc_open` is the same track with open exits.

## With the ROS package `rover_track_edges`

The same detector plus line memory, closed branch monitor and STOP sign detection, started by the rover launch files (`rc_edge_node.py` is then not needed). After building the world (`make_rc_world.py`) and `colcon build`:

```bash
bash <workspace>/src/rover_bringup/scripts/sim.sh start silesia_rc_closed mode:=track lines_source:=edges signs_source:=camera
```

Then set GUIDED and arm as above. `lines_source:=color` (default) keeps the original `line_detector`.

## Problems seen during testing

- With MAVROS 2.18 `apm.launch` has an empty default namespace: topics appear as `/state` instead of `/mavros/state` and `/odom` is never published. Fix in `rover_bringup/launch/common.launch.py`: pass `"namespace": "mavros"` to `apm.launch` AND `"namespace": ""` to the `nav.launch.py` include. Without the second one Nav2 inherits the namespace, loads no parameters and fails with `No critics defined for FollowPath`.
- Arming rejected with `PreArm: PRX1: No Data`: `gazebo-donkey.parm` sets `PRX1_TYPE 2`, which needs obstacle distance from the ROS side. For a test without it set `PRX1_TYPE 0` and `AVOID_ENABLE 0`.
