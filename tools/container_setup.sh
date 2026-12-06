#!/usr/bin/env bash
# One-time setup of OUR code inside Waveshare's ROS container (offline).
# Run on the Pi, outside Docker:
#     bash ~/doggy_ws/tools/ros.sh setup
# Safe to run again (e.g. after changing code: it rebuilds).
# A missing library does NOT stop the build: the other nodes still work.

WHEELS=/home/ws/pi_wheels_py310
WS=/home/ws/doggy_ws
ok()   { printf '  \033[32mOK\033[0m   %s\n' "$1"; }
bad()  { printf '  \033[31mMISSING\033[0m %s\n' "$1"; }
pipi() { python3 -m pip install -q --no-index --find-links "$WHEELS" "$@"; }

echo "== 1. checks"
PYV=$(python3 -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')
[ "$PYV" = "3.10" ] && ok "python $PYV" || bad "python is $PYV, wheels are for 3.10: tell Claude"
echo "       arch $(uname -m) | $(ldd --version 2>&1 | head -1) | $(python3 -m pip --version 2>&1 | cut -d' ' -f1-2)"
python3 -m pip --version >/dev/null 2>&1 && ok "pip" || bad "pip (python3 -m pip)"
python3 -m speaker.pcm_play --check 2>/dev/null && ok "sound output (speaker)" \
  || echo "       sound output: checked after the build"
[ -x /home/ws/piper/piper ] && ok "piper" || bad "/home/ws/piper/piper"
[ -d "$WHEELS" ] && ok "wheels folder" || bad "$WHEELS (copy it from the Mac first)"
python3 -c 'import cv_bridge' 2>/dev/null && ok "cv_bridge" || bad "cv_bridge"

echo "== 2. python libraries (offline)"
pipi "numpy<2" pyclipper shapely six tqdm pillow pyyaml pyserial && ok "basic libraries" || bad "basic libraries (see above)"
if pipi onnxruntime; then
  pipi --no-deps rapidocr_onnxruntime && ok "onnxruntime + rapidocr" || bad "rapidocr"
else
  bad "onnxruntime -> sign_reader will not start (run the others with: ros.sh dog sign_reader:=false)"
  echo "       for Claude: wheel file + tags this pip accepts:"
  ls "$WHEELS" | grep -i onnxruntime | sed 's/^/         /'
  python3 -m pip debug --verbose 2>/dev/null | grep -E 'cp310-cp310-(manylinux|linux)' | head -4 | sed 's/^/        /'
fi
python3 -c 'import numpy, onnxruntime; from rapidocr_onnxruntime import RapidOCR; print("  numpy", numpy.__version__, "onnxruntime", onnxruntime.__version__, "rapidocr OK")' 2>/dev/null

echo "== 3. build our workspace"
cd "$WS" || exit 1
colcon build --symlink-install > /tmp/colcon_build.log 2>&1; BUILD_RC=$?
grep -E 'Finished|Failed|Summary|ERROR|error:' /tmp/colcon_build.log | head -12
if [ $BUILD_RC -ne 0 ]; then
  bad "build FAILED (full output: /tmp/colcon_build.log inside the container)"
  exit 1
fi
if [ -f "$WS/install/setup.bash" ]; then
  ok "built: ros.sh now loads it automatically"
  source "$WS/install/setup.bash"
  echo "== 4. sound"
  python3 -m speaker.pcm_play --check && ok "sound output" || bad "sound output (see above)"
else
  bad "build failed"
fi
