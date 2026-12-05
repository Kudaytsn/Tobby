#!/usr/bin/env bash
# Collects facts about the robot's Pi into ~/pi_info.txt. Read-only: it
# installs and changes nothing. Run on the Pi:   bash ~/doggy_ws/tools/pi_info.sh
# Then copy the file to the Mac:  scp <user>@<robot-ip>:~/pi_info.txt .

OUT=~/pi_info.txt
exec > >(tee "$OUT") 2>&1

section() { printf '\n===== %s =====\n' "$1"; }
have() { command -v "$1" >/dev/null 2>&1; }

section "system"
echo "user: $(whoami)   host: $(hostname)   ip: $(hostname -I 2>/dev/null)"
grep -E '^(PRETTY_NAME)=' /etc/os-release
uname -m
echo "cpus: $(nproc)"; free -h | head -2
have vcgencmd && vcgencmd measure_temp
python3 --version

section "ROS installs"
ls /opt/ros 2>/dev/null || echo "no /opt/ros on host"
for d in /opt/ros/*/setup.bash; do [ -f "$d" ] && source "$d"; done
echo "ROS_DISTRO=${ROS_DISTRO:-none}"

section "workspaces in home"
ls ~
find ~ -maxdepth 3 -name setup.bash -path '*install*' 2>/dev/null

section "docker"
if have docker; then
  D="docker"; docker ps >/dev/null 2>&1 || D="sudo -n docker"
  echo "--- all containers:"; $D ps -a --format '{{.Names}}  {{.Image}}  {{.Status}}  {{.Ports}}' 2>&1
  echo "--- images:"; $D images 2>&1 | head -10
  for c in $($D ps -a --format '{{.Names}}' 2>/dev/null); do
    echo "--- $c: restart / network / privileged / devices / mounts"
    $D inspect -f '{{.HostConfig.RestartPolicy.Name}} | {{.HostConfig.NetworkMode}} | priv={{.HostConfig.Privileged}} | {{range .HostConfig.Devices}}{{.PathOnHost}} {{end}}| {{range .Mounts}}{{.Source}}->{{.Destination}} {{end}}' "$c" 2>&1
  done
else
  echo "docker not installed"
fi

section "autostart (crontab, rc.local)"
crontab -l 2>&1 | grep -v '^#'
[ -f /etc/rc.local ] && grep -v '^#' /etc/rc.local
ls ~/*.sh 2>/dev/null

section "listening ports"
have ss && ss -ltnp 2>/dev/null | awk 'NR>1{print $4, $6}' | cut -c1-120

section "ROS packages we care about"
for ws in ~/*/install/setup.bash; do [ -f "$ws" ] && source "$ws"; done
if have ros2; then
  ros2 pkg list 2>/dev/null | grep -E 'ugv|nav2_bringup|usb_cam|depthai|ldlidar|cv_bridge|image_proc' || echo "none found"
else
  echo "ros2 command not available on host"
fi

section "running ROS / robot programs"
ps -eo pid,user,cmd | grep -E 'ros2|_node|launch|app\.py|jupyter|ugv' | grep -v grep | cut -c1-160
have systemctl && systemctl list-units --type=service --state=running --no-pager 2>/dev/null \
  | grep -iE 'ugv|ros|jupyter|app|robot' || true

section "devices"
ls -l /dev/video* /dev/ttyAMA* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
echo "--- who holds camera / serial:"
have fuser && sudo -n fuser -v /dev/video0 /dev/ttyAMA0 2>&1 | head -20 || echo "(fuser needs sudo; skipped)"

section "cameras"
if have v4l2-ctl; then
  v4l2-ctl --list-devices 2>&1
  echo "--- /dev/video0 MJPG sizes:"
  v4l2-ctl -d /dev/video0 --list-formats-ext 2>&1 | awk '/MJPG/{f=1} /YUYV/{f=0} f' | grep -E 'Size|Interval' | head -40
else
  echo "v4l2-ctl missing (sudo apt install v4l-utils)"
fi

section "python libraries"
python3 - <<'EOF'
for name in ['numpy', 'cv2', 'cv_bridge', 'onnxruntime', 'rapidocr_onnxruntime', 'gpiozero', 'yaml']:
    try:
        m = __import__(name)
        print(f'{name:22s} OK  {getattr(m, "__version__", "")}')
    except Exception as e:
        print(f'{name:22s} MISSING  ({type(e).__name__}: {e})')
EOF
pip3 --version 2>&1

section "audio / bluetooth (for the speaker node later)"
have aplay && aplay -l 2>&1 | head -10
have bluetoothctl && timeout 5 bluetoothctl list 2>&1
have piper && echo "piper: $(command -v piper)" || echo "piper not installed"

section "done"
echo "Saved to $OUT"
