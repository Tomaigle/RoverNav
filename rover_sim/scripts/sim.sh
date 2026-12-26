#!/usr/bin/env bash
# usage: sim.sh start [world] | stop | attach     (run inside ros2-jazzy)
# world: donkey_flat (default) | donkey_pillars ;  HEADLESS=1 for no GUI
W=/home/bartek/Coding/ros2/rover_ws/rover_sim
WS=/home/bartek/Coding/ros2/rover_ws
AG=/home/bartek/Coding/ros2/ardupilot_gazebo
AP=/home/bartek/Coding/ros2/ardupilot
S=rover
cmd=${1:-start}
world=${2:-donkey_flat}

stop() {
  tmux has-session -t $S 2>/dev/null && {
    tmux send-keys -t $S:sitl "mode hold" Enter
    tmux send-keys -t $S:nav C-c
    sleep 3
    tmux kill-session -t $S
  }
  pkill -f ardurover
  pkill -f mavproxy
  pkill -f "gz sim"
  pkill -f parameter_bridge
  pkill -f scan_to_obstacle
  pkill -f "mavros_node"
  pkill -f robot_state_publisher
  pkill -f static_transform_publisher
  pkill -f common.launch.py
  pkill -f odom_node
  pkill -f vehicle_node
  pkill -f /opt/ros/jazzy/lib/nav2_
  pkill rviz2
  sleep 1
}
case $cmd in
stop)
  stop
  exit 0
  ;;
attach) exec tmux attach -t $S ;;
esac

stop
f=$W/worlds/$world.sdf
[ -f "$f" ] || f=$AG/worlds/$world.sdf
[ -f "$f" ] || {
  echo "world $world not found"
  exit 1
}
wn=$(grep -o '<world name="[^"]*"' "$f" | head -1 | cut -d'"' -f2)
gzflag=-r
[ "${HEADLESS:-0}" = 1 ] && gzflag="-r -s"
src="source /opt/ros/jazzy/setup.bash"

tmux new-session -d -s $S -n gz /bin/bash
sleep 1
tmux send-keys -t $S:gz "$src; export GZ_SIM_RESOURCE_PATH=$W/models:$W/worlds:$AG/models:$AG/worlds:\$GZ_SIM_RESOURCE_PATH; gz sim -v4 $gzflag $f" Enter
for i in $(seq 60); do
  timeout 2 gz topic -e -t /world/$wn/stats -n 1 >/dev/null 2>&1 && break
  sleep 1
done
[ $i -lt 60 ] || {
  echo 'gazebo did not start: tmux capture-pane -p -t rover:gz'
  exit 1
}
echo "gazebo up ($wn)"

tmux new-window -t $S -n sitl /bin/bash
sleep 1
tmux send-keys -t $S:sitl "cd $AP && Tools/autotest/sim_vehicle.py -v Rover -f rover --model JSON --add-param-file $W/config/gazebo-donkey.parm --out 127.0.0.1:14551 --console --mavproxy-args=--streamrate=-1" Enter
for i in $(seq 90); do
  ss -ltn | grep -q :5760 && break
  sleep 1
done
[ $i -lt 90 ] || {
  echo 'sitl did not start: tmux capture-pane -p -t rover:sitl'
  exit 1
}
sleep 5
echo "sitl up"

tmux new-window -t $S -n bridge /bin/bash
sleep 1
tmux send-keys -t $S:bridge "$src; ros2 run ros_gz_bridge parameter_bridge '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'" Enter
tmux new-window -t $S -n mavros /bin/bash
sleep 1
tmux send-keys -t $S:mavros "$src; ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14551@" Enter

# --- clock, TF, robot model, RViz ---
URDF=$W/models/donkey_ardu/donkey.urdf
{
  echo "robot_state_publisher:"
  echo "  ros__parameters:"
  echo "    use_sim_time: true"
  echo "    robot_description: |"
  sed 's/^/      /' $URDF
} >/tmp/rsp.yaml

tmux new-window -t $S -n clock /bin/bash
sleep 1
tmux send-keys -t $S:clock "$src; ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'" Enter
tmux new-window -t $S -n tf /bin/bash
sleep 1
tmux send-keys -t $S:tf "$src; ros2 run tf2_ros static_transform_publisher --x 0.05 --y 0 --z 0.25 --frame-id base_link --child-frame-id donkey/base_link/gpu_lidar --ros-args -p use_sim_time:=true" Enter
tmux new-window -t $S -n rsp /bin/bash
sleep 1
tmux send-keys -t $S:rsp "$src; ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file /tmp/rsp.yaml" Enter
if [ "${HEADLESS:-0}" != 1 ]; then
  tmux new-window -t $S -n rviz /bin/bash
  sleep 1
  tmux send-keys -t $S:rviz "$src; rviz2 --ros-args -p use_sim_time:=true" Enter
fi

tmux new-window -t $S -n rates /bin/bash
sleep 1
tmux send-keys -t $S:rates "$src; sleep 10; for id in 32 31; do ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \"{message_id: \$id, message_rate: 30.0}\"; done" Enter

tmux new-window -t $S -n maptf /bin/bash
sleep 1
tmux send-keys -t $S:maptf "$src; ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom --ros-args -p use_sim_time:=true" Enter

# --- rover_odom, rover_vehicle, Nav2 ---
tmux new-window -t $S -n nav /bin/bash
sleep 1
tmux send-keys -t $S:nav "$src; source /home/bartek/Coding/ros2/rover_ws/install/setup.bash; ros2 launch rover_nav common.launch.py use_sim_time:=true" Enter

echo "all up: sim.sh attach   (ctrl-b n = next window)"
