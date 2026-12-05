#!/usr/bin/env bash
# Shortcut into Waveshare's ROS 2 container. Run on the Pi (outside Docker):
#
#   bash ~/doggy_ws/tools/ros.sh             ROS shell inside the container (ROS already set up)
#   bash ~/doggy_ws/tools/ros.sh teleop      robot driver + lidar + joystick, all in one tab
#   bash ~/doggy_ws/tools/ros.sh loud        speaker to 100% (also done by setup and dog)
#   bash ~/doggy_ws/tools/ros.sh setup       one-time: install our libraries + build doggy_ws (again after code changes)
#   bash ~/doggy_ws/tools/ros.sh dog [args]  robot + all our nodes (guide_dog.launch.py), e.g.  ros.sh dog robot:=false
#
# Learned course (docs/ROUTE.md). NAME is optional (default: demo), launch switches may follow:
#   bash ~/doggy_ws/tools/ros.sh teach [NAME]   drive the course by joystick: builds the map + records the route
#   bash ~/doggy_ws/tools/ros.sh save [NAME]    2nd tab, BEFORE stopping teach: writes the map + route to disk
#   bash ~/doggy_ws/tools/ros.sh follow [NAME]  drives the course by itself (gamepad A = start / pause)
#   bash ~/doggy_ws/tools/ros.sh record [NAME]  re-record the route in the existing map (joystick)
#   bash ~/doggy_ws/tools/ros.sh route          2nd tab: live route status (position, points, distance off)
#   bash ~/doggy_ws/tools/ros.sh go | stop      2nd tab: start / pause the route without the gamepad
#   bash ~/doggy_ws/tools/ros.sh odom           2nd tab: odometry check for calibration
#
#   bash ~/doggy_ws/tools/ros.sh <command>   run one command, e.g.  ros.sh ros2 topic echo /cmd_vel
#
# Ctrl-C stops everything it started.

C=ugv_rpi_ros_humble
SETUP='source /opt/ros/humble/setup.bash
source /home/ws/ugv_ws/install/setup.bash
[ -f /home/ws/doggy_ws/install/setup.bash ] && source /home/ws/doggy_ws/install/setup.bash
export UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld19'

if [ "$(docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null)" != true ]; then
  echo "[ros.sh] starting container $C ..."
  docker start "$C" >/dev/null || exit 1
fi

health() {   # background health logger (see tools/health_log.sh), once
  pgrep -f health_log.sh >/dev/null || \
    nohup bash "$(dirname "$0")/health_log.sh" >/dev/null 2>&1 &
}

loud() {   # speaker to full volume (resets at reboot), same as we set by hand earlier
  for ctl in Speaker PCM Master; do
    amixer -q -c Device sset "$ctl" 100% unmute 2>/dev/null && break
  done
  command -v wpctl >/dev/null && wpctl set-volume @DEFAULT_AUDIO_SINK@ 1.0 2>/dev/null
  command -v wpctl >/dev/null && wpctl set-mute @DEFAULT_AUDIO_SINK@ 0 2>/dev/null
  echo "[ros.sh] speaker volume set to 100%"
}

case "$1" in
  "")
    exec docker exec -it "$C" bash -c "$SETUP
echo '[ros.sh] inside the ROS container, ROS is set up. exit = leave'
exec bash" ;;
  teleop)
    exec docker exec -it "$C" bash -c "$SETUP
ros2 launch ugv_bringup bringup_lidar.launch.py use_rviz:=false &
BRINGUP=\$!
trap 'kill \$BRINGUP 2>/dev/null; wait \$BRINGUP 2>/dev/null' EXIT
echo '[ros.sh] waiting 8 s for the robot driver ...'
sleep 8
ros2 launch ugv_tools teleop_twist_joy.launch.py" ;;
  loud)
    loud; exit 0 ;;
  setup)
    loud; health
    exec docker exec -it "$C" bash -c "$SETUP
bash /home/ws/doggy_ws/tools/container_setup.sh" ;;
  dog)
    shift
    loud; health
    exec docker exec -it "$C" bash -c "$SETUP
ros2 launch guide_dog_bringup guide_dog.launch.py $*" ;;
  teach|record|follow)
    MODE=$1; shift
    NAME=demo
    case "$1" in ""|*:=*) ;; *) NAME=$1; shift ;; esac
    loud; health
    exec docker exec -it "$C" bash -c "$SETUP
ros2 launch guide_dog_bringup route.launch.py mode:=$MODE route:=$NAME $*" ;;
  save)
    D=/home/ws/doggy_ws/routes/${2:-demo}
    exec docker exec -it "$C" bash -c "$SETUP
mkdir -p $D && rm -f $D/map.yaml
ros2 topic pub --once /route/cmd std_msgs/msg/String 'data: save' >/dev/null
ros2 run nav2_map_server map_saver_cli -f $D/map --ros-args -p save_map_timeout:=10.0 -p map_subscribe_transient_local:=false
[ -f $D/map.yaml ] || ros2 run nav2_map_server map_saver_cli -f $D/map
echo; ls -la $D
[ -f $D/map.yaml ] && [ -f $D/path.yaml ] && echo '[ros.sh] SAVED: map + route. Now Ctrl-C the teach tab.' \
  || echo '[ros.sh] NOT complete (map.yaml and path.yaml must both be there): is teach still running?'" ;;
  route)
    exec docker exec -it "$C" bash -c "$SETUP
ros2 topic echo /route/status --field data" ;;
  go|stop)
    WORD=$1; [ "$WORD" = go ] && WORD=start
    exec docker exec -it "$C" bash -c "$SETUP
ros2 topic pub --once /route/cmd std_msgs/msg/String 'data: $WORD'" ;;
  odom)
    exec docker exec -it "$C" bash -c "$SETUP
python3 /home/ws/doggy_ws/tools/odom_check.py" ;;
  *)
    exec docker exec -it "$C" bash -c "$SETUP
$*" ;;
esac
