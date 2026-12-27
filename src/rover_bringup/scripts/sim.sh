#!/usr/bin/env bash
# usage: sim.sh start [world] | stop | attach     (run inside ros2-jazzy)
# world: donkey_flat (default) | any .sdf name in rover_sim or ardupilot_gazebo worlds ;  HEADLESS=1 for no GUI
W=/home/bartek/Coding/ros2/rover_ws/src/rover_sim
WS=/home/bartek/Coding/ros2/rover_ws
AG=/home/bartek/Coding/ros2/ardupilot_gazebo
AP=/home/bartek/Coding/ros2/ardupilot
S=rover
cmd=${1:-start}
world=${2:-donkey_flat}

stop() {
  tmux has-session -t $S 2>/dev/null && {
    tmux send-keys -t $S:sitl "mode hold" Enter
    tmux send-keys -t $S:ros C-c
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
  pkill -f sim.launch.py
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
[ -f $WS/install/rover_bringup/share/rover_bringup/launch/sim.launch.py ] || {
  echo "rover_bringup not built"
  exit 1
}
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

# --- ROS nodes: bridges, TF, MAVROS, robot model, common.launch.py ---
tmux new-window -t $S -n ros /bin/bash
sleep 1
tmux send-keys -t $S:ros "$src; source $WS/install/setup.bash; ros2 launch rover_bringup sim.launch.py" Enter

tmux new-window -t $S -n rates /bin/bash
sleep 10
tmux send-keys -t $S:rates "$src; ros2 topic echo --once --filter 'm.connected' /mavros/state mavros_msgs/msg/State >/dev/null; for id in 32 31; do ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \"{message_id: \$id, message_rate: 30.0}\"; done" Enter
#--- rGUI helpers ---

RVIZ_CFG=/home/bartek/.local/share/distrobox-homes/ros2-jazzy/.rviz2/rover_test.rviz
if [ "${HEADLESS:-0}" != 1 ]; then
  tmux new-window -t $S -n rviz /bin/bash
  sleep 1
  tmux send-keys -t $S:rviz "$src; source $WS/install/setup.bash; rviz2 -d $RVIZ_CFG --ros-args -p use_sim_time:=true" Enter
fi

echo "all up: sim.sh attach   (ctrl-b n = next window)"
