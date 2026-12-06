#!/usr/bin/env bash
# Shortcut into Waveshare's ROS 2 container. Run on the Pi (outside Docker):
#
#   bash ~/doggy_ws/tools/ros.sh             ROS shell inside the container (ROS already set up)
#   bash ~/doggy_ws/tools/ros.sh teleop      robot driver + lidar + joystick, all in one tab
#   bash ~/doggy_ws/tools/ros.sh loud        speaker to 100% (also done by setup and dog)
#   bash ~/doggy_ws/tools/ros.sh reset       stop EVERYTHING in the container (after a lost connection)
#   bash ~/doggy_ws/tools/ros.sh setup       one-time: install our libraries + build doggy_ws (again after code changes)
#   bash ~/doggy_ws/tools/ros.sh update      after copying new code: setup, then restart the demo in the
#                                            background (no reboot). Build fails -> demo NOT restarted.
#   bash ~/doggy_ws/tools/ros.sh dog [args]  robot + all our nodes (guide_dog.launch.py), e.g.  ros.sh dog robot:=false
#
# Learned course (docs/ROUTE.md). NAME is optional (default: demo), launch switches may follow:
#   bash ~/doggy_ws/tools/ros.sh teach [NAME]   drive the course by joystick: builds the map + records the route
#   bash ~/doggy_ws/tools/ros.sh save [NAME]    2nd tab, BEFORE stopping teach: writes the map + route to disk
#   bash ~/doggy_ws/tools/ros.sh follow [NAME]  drives the course by itself (gamepad A = start / pause)
#   bash ~/doggy_ws/tools/ros.sh record [NAME]  re-record the route in the existing map (joystick)
#   bash ~/doggy_ws/tools/ros.sh route          2nd tab: live route status (position, points, distance off)
#   bash ~/doggy_ws/tools/ros.sh go | stop      2nd tab: start / pause the route without the gamepad
#   bash ~/doggy_ws/tools/ros.sh home           2nd tab: robot was put back on START (= gamepad B)
#   bash ~/doggy_ws/tools/ros.sh demo [NAME]    follow without a terminal (used by autostart, log: ~/doggy_ws/demo.log)
#                                               camera + sign reader ON (hold Y). Off: ros.sh demo demo camera:=false sign_reader:=false
#   bash ~/doggy_ws/tools/ros.sh autostart on|off   start the demo by itself after every boot
#                                               (then: power on, wait for "Route ready.", gamepad A)
#   bash ~/doggy_ws/tools/ros.sh odom           2nd tab: odometry check for calibration
#   bash ~/doggy_ws/tools/ros.sh check          2nd tab while teach runs: TF / map diagnosis -> routes/check.txt
#
#   bash ~/doggy_ws/tools/ros.sh <command>   run one command, e.g.  ros.sh ros2 topic echo /cmd_vel
#
# Ctrl-C stops everything it started.

C=ugv_rpi_ros_humble
SETUP='source /opt/ros/humble/setup.bash
source /home/ws/ugv_ws/install/setup.bash
[ -f /home/ws/doggy_ws/install/setup.bash ] && source /home/ws/doggy_ws/install/setup.bash
export UGV_MODEL=ugv_rover LDLIDAR_MODEL=ld19'

# The container mounts the Pi's sound socket. It must EXIST before the container
# starts: otherwise Docker makes an empty folder in its place and the container
# cannot start again until the next reboot ("error mounting .../pulse/native").
PULSE=/run/user/1000/pulse/native
pulse_ready() {   # wait up to $1 s for the sound socket
  for _ in $(seq 1 "$1"); do [ -S "$PULSE" ] && return 0; sleep 1; done
  [ -S "$PULSE" ]
}
container_up() {
  if [ "$(docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null)" = true ]; then
    # The container holds the sound socket it saw when it started. If the Pi's sound
    # system restarted since, that one is dead (= no speech at all): restart the container.
    if [ -S "$PULSE" ]; then
      HOST_ID=$(stat -c %i "$PULSE")
      IN_ID=$(docker exec "$C" stat -c %i "$PULSE" 2>/dev/null)
      if [ "$HOST_ID" != "$IN_ID" ]; then
        echo "[ros.sh] sound link in the container is stale: restarting the container ..."
        docker restart -t 3 "$C" >/dev/null || exit 1
        sleep 2
      fi
    else
      echo "[ros.sh] WARNING: no sound socket $PULSE on the Pi: the robot will be silent."
    fi
    return 0
  fi
  WAIT=20; [ "$1" = demo ] && WAIT=180          # at boot the sound system needs a while
  if ! pulse_ready "$WAIT"; then
    if [ -d "$PULSE" ]; then
      echo "[ros.sh] BROKEN: $PULSE is a folder (Docker made it when the sound system was not up)."
      echo "[ros.sh] Fix:  sudo rm -rf $PULSE && sudo reboot"
    else
      echo "[ros.sh] no sound socket $PULSE (nobody logged in?). Not starting the container,"
      echo "[ros.sh] it would break. Run once:  sudo loginctl enable-linger $USER   then reboot."
    fi
    exit 1
  fi
  echo "[ros.sh] starting container $C ..."
  docker start "$C" >/dev/null || exit 1
}
case "$1" in autostart|loud) ;; *) container_up "$1" ;; esac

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

fresh() {   # a lost ssh connection leaves the old run going inside the container: two robot
            # drivers on one serial port + two odometries = garbage positions. Clear it first.
  if docker exec "$C" pgrep -f 'ros2 launch|ugv_bringup|slam_gmapping|amcl' >/dev/null 2>&1; then
    echo "[ros.sh] an old run is still going inside the container: restarting the container ..."
    docker restart -t 3 "$C" >/dev/null || exit 1
    sleep 3
  fi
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
  reset)
    echo "[ros.sh] restarting the container: stops everything that runs in it ..."
    docker restart -t 3 "$C" >/dev/null && echo "[ros.sh] done, clean start"; exit ;;
  setup)
    loud; health
    exec docker exec -it "$C" bash -c "$SETUP
bash /home/ws/doggy_ws/tools/container_setup.sh" ;;
  update)
    loud; health
    if ! docker exec -it "$C" bash -c "$SETUP
bash /home/ws/doggy_ws/tools/container_setup.sh"; then
      echo "[ros.sh] BUILD FAILED: the demo was NOT restarted. Send Claude the output above."
      exit 1
    fi
    echo "[ros.sh] build OK: restarting the demo in the background ..."
    nohup bash "$0" demo >> /home/ws/doggy_ws/demo.log 2>&1 &
    echo "[ros.sh] wait ~1 min for 'Route ready.'   live log: tail -f ~/doggy_ws/demo.log"
    exit ;;
  dog)
    shift
    fresh; loud; health
    exec docker exec -it "$C" bash -c "$SETUP
ros2 launch guide_dog_bringup guide_dog.launch.py $*" ;;
  teach|record|follow)
    MODE=$1; shift
    NAME=demo
    case "$1" in ""|*:=*) ;; *) NAME=$1; shift ;; esac
    fresh; loud; health
    exec docker exec -it "$C" bash -c "$SETUP
ros2 launch guide_dog_bringup route.launch.py mode:=$MODE route:=$NAME $*" ;;
  demo)
    # follow without a terminal: for the boot autostart (no -it, output to the log)
    shift
    NAME=demo
    case "$1" in ""|*:=*) ;; *) NAME=$1; shift ;; esac
    fresh; loud; health
    echo "[ros.sh] $(date) demo: follow route $NAME"
    exec docker exec "$C" bash -c "$SETUP
ros2 launch guide_dog_bringup route.launch.py mode:=follow route:=$NAME $*" ;;
  autostart)
    LINE='@reboot sleep 30 && XDG_RUNTIME_DIR=/run/user/1000 bash /home/ws/doggy_ws/tools/ros.sh demo >> /home/ws/doggy_ws/demo.log 2>&1'
    case "$2" in
      on)  # the sound system (and its socket the container needs) must start at boot
           # without anyone logged in: "linger" for this user
           sudo loginctl enable-linger "$USER" || { echo "[ros.sh] could not enable linger"; exit 1; }
           (crontab -l 2>/dev/null | grep -v 'ros.sh demo'; echo "$LINE") | crontab - \
             && echo "[ros.sh] ON: from the NEXT boot on, the robot starts the demo by itself (~1-2 min, says 'Route ready.')." \
             && echo "[ros.sh] To start it right now: sudo reboot   (or: bash ~/doggy_ws/tools/ros.sh demo)" ;;
      off) crontab -l 2>/dev/null | grep -v 'ros.sh demo' | crontab -
           echo "[ros.sh] OFF. If the demo is running now, stop it with: ros.sh reset" ;;
      *)   crontab -l 2>/dev/null | grep -q 'ros.sh demo' && echo "[ros.sh] autostart is ON" \
             || echo "[ros.sh] autostart is OFF"; echo "use: ros.sh autostart on | off" ;;
    esac
    exit ;;
  save)
    D=/home/ws/doggy_ws/routes/${2:-demo}
    exec docker exec -it "$C" bash -c "$SETUP
mkdir -p $D && rm -f $D/map.yaml
ros2 topic pub --once /route/cmd std_msgs/msg/String 'data: save' >/dev/null
ros2 run nav2_map_server map_saver_cli -f $D/map --ros-args -p save_map_timeout:=10.0 -p map_subscribe_transient_local:=false
[ -f $D/map.yaml ] || ros2 run nav2_map_server map_saver_cli -f $D/map --ros-args -p save_map_timeout:=10.0
echo; ls -la $D
[ -f $D/map.yaml ] && [ -f $D/path.yaml ] && echo '[ros.sh] SAVED: map + route. Now Ctrl-C the teach tab.' \
  || echo '[ros.sh] NOT complete (map.yaml and path.yaml must both be there): is teach still running?'" ;;
  route)
    exec docker exec -it "$C" bash -c "$SETUP
echo '[ros.sh] waiting for the route node (start teach / follow in another tab) ...'
ros2 topic echo /route/status std_msgs/msg/String --field data" ;;
  check)
    OUT=/home/ws/doggy_ws/routes/check.txt
    exec docker exec -it "$C" bash -c "$SETUP
mkdir -p /home/ws/doggy_ws/routes
echo '[ros.sh] collecting position / map info for ~25 s (teach must be running in another tab) ...'
{
echo '== date'; date
echo '== nodes'; ros2 node list
echo '== who publishes /tf'; ros2 topic info /tf -v | grep -E 'Node name|Publisher count'
echo '== who publishes /map'; ros2 topic info /map -v | grep -E 'Node name|Publisher count|Subscription count'
echo '== who publishes /odom'; ros2 topic info /odom -v | grep -E 'Node name|Publisher count'
echo '== odom -> base_footprint'; timeout 4 ros2 run tf2_ros tf2_echo odom base_footprint
echo '== map -> odom'; timeout 4 ros2 run tf2_ros tf2_echo map odom
echo '== map -> base_footprint'; timeout 4 ros2 run tf2_ros tf2_echo map base_footprint
echo '== base_footprint -> base_lidar_link'; timeout 4 ros2 run tf2_ros tf2_echo base_footprint base_lidar_link
echo '== /odom once'; timeout 4 ros2 topic echo /odom --once --field pose.pose
echo '== /scan header'; timeout 4 ros2 topic echo /scan --once --field header
echo '== /map info'; timeout 8 ros2 topic echo /map --once --field info
echo '== map_saver'; ros2 pkg executables nav2_map_server
} > $OUT 2>&1
echo; cat $OUT; echo; echo \"[ros.sh] written to $OUT\"" ;;
  go|stop|home)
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
