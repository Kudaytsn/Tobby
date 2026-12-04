# Testing the sign reader (no GPIO needed)

When you are on the robot's hotspot you have **no internet**, so you can't ask
Claude for help. Keep this file open in VS Code (it's on your Mac) and follow it
offline. Fill in the **Results** table at the bottom and bring it back.

What replaces missing hardware:

| Missing | Use instead |
|---|---|
| Handle buttons (GPIO) | `ros2 run pace_control handle_keyboard` (keys over SSH) |
| Robot / ROS on the Mac | `tools/sign_test.py` (same vision code, no ROS) |

---

## Step 0 — On your Mac, right now (internet OK)

Already set up: `.venv` (Python 3.11 + OpenCV, onnxruntime, RapidOCR, ultralytics)
and `models/yolo11n_640.onnx`, `models/yolo11n_320.onnx`.

```bash
cd ~/Desktop/"doggy "
# live webcam: point it at a stop sign / traffic light picture on your phone,
# and at text (a book cover, a printed sign). Keys: r = read text, s = save, q = quit
.venv/bin/python tools/sign_test.py --yolo models/yolo11n_640.onnx --ocr --camera 0 --show
```
macOS will ask for camera permission for VS Code / Terminal the first time.

Things to notice: how far away text still reads, how bad it gets when the
camera moves, how the "looks red/green" guess behaves.

---

## Step 1 — Get onto the Pi and copy the files

1. Turn on the robot, join its hotspot on the Mac.
2. `ssh <user>@<robot-ip>` (Waveshare images often use user `ws`; the IP is
   usually shown on the robot's screen).
3. Find out how ROS runs on this Pi — write the answers in **Results**:
   ```bash
   docker ps                 # any containers listed? -> ROS is in Docker
   ls ~                      # where is Waveshare's workspace? (ugv_ws?)
   ros2 --help >/dev/null && echo "ROS on host"   # may need: source /opt/ros/humble/setup.bash
   ```
   If ROS runs **inside Docker**, do all the following steps inside that
   container (`docker exec -it <name> bash`), and copy files into a folder it mounts.
4. From the **Mac** (second terminal), copy the code and models:
   ```bash
   cd ~/Desktop/"doggy "
   ssh <user>@<robot-ip> 'mkdir -p ~/doggy_ws ~/models'
   rsync -avz src tools <user>@<robot-ip>:~/doggy_ws/
   scp models/yolo11n_640.onnx models/yolo11n_320.onnx <user>@<robot-ip>:~/models/
   ```
   Then on the **Pi** run the read-only check script; it saves `~/pi_info.txt`
   (bring this file back for Claude, together with the Results table):
   ```bash
   bash ~/doggy_ws/tools/pi_info.sh
   ```
5. On the **Pi**: Python libraries. Keep `numpy<2`: ROS Humble's `cv_bridge`
   breaks with NumPy 2.
   ```bash
   pip3 install --user "numpy<2" onnxruntime rapidocr_onnxruntime
   python3 -c "import cv_bridge, onnxruntime, rapidocr_onnxruntime; print('ok')"
   ```
6. Build our workspace on top of Waveshare's:
   ```bash
   cd ~/doggy_ws
   source /opt/ros/humble/setup.bash
   source ~/ugv_ws/install/setup.bash        # adjust if their workspace is elsewhere
   colcon build --symlink-install
   source install/setup.bash                 # do these 3 `source` lines in EVERY new terminal
   ```
   **Tip:** you'll need several terminals. Run `tmux` on the Pi:
   `Ctrl-b c` = new window, `Ctrl-b n` = next window. If SSH drops, `tmux attach`
   gets everything back.

If the camera or serial port is "busy" in later steps, something else (e.g.
Waveshare's own web app) has it: `sudo fuser -v /dev/video0 /dev/ttyAMA0`.

---

## Step 2 — Bullet 1: gimbal direction, limits, conflicts

Start Waveshare's driver (it turns `/ugv/joint_states` into gimbal commands):
```bash
ros2 run ugv_bringup ugv_driver
```

**a) Does anything else publish to the gimbal topic?**
```bash
ros2 topic info /ugv/joint_states -v
```
Only `sign_reader` (later) should publish. If another publisher shows up
(e.g. a joint_state_publisher from `ugv_description`), write down its node name:
it would fight `sign_reader` for the camera.

**b) Which way is "positive"?** (0.5 rad ≈ 29°)
```bash
J="name: ['pt_base_link_to_pt_link1', 'pt_link1_to_pt_link2']"
ros2 topic pub --once /ugv/joint_states sensor_msgs/msg/JointState "{$J, position: [0.5, 0.0]}"
```
Camera turned **left** (seen from behind the robot) → `pan_sign = 1.0`. Right → `pan_sign = -1.0`.
```bash
ros2 topic pub --once /ugv/joint_states sensor_msgs/msg/JointState "{$J, position: [0.0, 0.3]}"
```
Camera tilted **up** → `tilt_sign = 1.0`. Down → `tilt_sign = -1.0`.
Back to center: `... "{$J, position: [0.0, 0.0]}"`

**c) Limits.** Step pan by 0.5 rad (0.5, 1.0, 1.5, -0.5, ...) and tilt by 0.25.
**Stop as soon as the servo buzzes, strains or hits something.** Write down the
last good angle in degrees (rad × 57.3).

---

## Step 3 — Bullet 2: camera resolution

Stop any camera node first (it holds `/dev/video0`).

**a) What can the camera do?**
```bash
sudo apt install -y v4l-utils     # if missing
v4l2-ctl -d /dev/video0 --list-formats-ext | grep -A1 -i mjpg | head -40
```
Note the biggest MJPG size that does ≥ 15 fps.

**Live view (do this first, it makes aiming easy).** On the Pi:
```bash
cd ~/doggy_ws
python3 tools/sign_test.py --yolo ~/models/yolo11n_640.onnx --ocr \
  --camera 0 --width 1280 --height 720 --stream 8000 --save ~/out/live
```
On the Mac, open **http://<robot-ip>:8000** in the browser. You see the camera
with detection boxes; the top bar shows resolution, fps, sharpness and YOLO time.
**Read text** runs OCR on the current frame (result under the video and in the
SSH terminal), **Save frame** saves it on the Pi. `Ctrl-C` in SSH stops it.
It uses `/dev/video0` directly, so usb_cam must not be running at the same time.

**b) Reading distance test.** Print a sign (or use a laptop screen) with
**5 cm tall letters**. Put the robot 1, 2, 3, 4 m away. At each distance:
```bash
cd ~/doggy_ws
python3 tools/sign_test.py --ocr --camera 0 --width 640  --height 480 --frames 3 --save ~/out/640
python3 tools/sign_test.py --ocr --camera 0 --width 1280 --height 720 --frames 3 --save ~/out/1280
```
(and 1920x1080 if the camera supports it). The tool prints the real
resolution it got — check it isn't silently still 640x480. Write down the
farthest distance that still reads correctly for each resolution.
Copy the pictures to the Mac later with `scp -r <user>@<robot-ip>:~/out .`

**c) Run the ROS camera at the chosen size** (overrides Waveshare's 640x480):
```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 -p pixel_format:=mjpeg2rgb \
  -p image_width:=1280 -p image_height:=720 -p framerate:=15.0
ros2 topic list | grep image          # note the exact image topic name
ros2 topic hz /image_raw              # should be close to the framerate
```
Watch `top` meanwhile: decoding big frames costs CPU.

---

## Step 4 — Bullets 3 & 4: YOLO on the Pi + speed

Use any photo with a stop sign / text, e.g. one saved in Step 3 (`~/out/...jpg`).

```bash
cd ~/doggy_ws
python3 tools/sign_test.py --yolo ~/models/yolo11n_640.onnx --size 640 --ocr --bench 20 ~/out/1280/frame_001.jpg
python3 tools/sign_test.py --yolo ~/models/yolo11n_320.onnx --size 320 --bench 20 ~/out/1280/frame_001.jpg
python3 tools/sign_test.py --ocr --bench 10 ~/out/640/frame_001.jpg
```
Then do it again **while the robot stack is running** (another terminal:
`ros2 launch ugv_bringup bringup_lidar.launch.py`, and Nav2 if you have it) — that's
the real-life number.

How to decide:
- YOLO median **< 150 ms** with the stack running → keep 640, `rate: 4.0`.
- 150–300 ms → use the 320 model (`yolo_size: 320`) or `rate: 2.0`.
- OCR is only used when the user asks, so up to ~1 s per frame is fine.

Also check the stop sign is still **detected** with the 320 model at 3–4 m.

---

## Step 5 — Everything together (keyboard instead of handle)

One tmux window each (all with the 3 `source` lines):

```bash
# 1  robot base + gimbal driver
ros2 launch ugv_bringup bringup_lidar.launch.py
# 2  camera (from Step 3c)
ros2 run usb_cam usb_cam_node_exe --ros-args -p image_width:=1280 -p image_height:=720 -p pixel_format:=mjpeg2rgb
# 3  sign reader — use YOUR values from Steps 2-4
ros2 run sign_reader sign_reader --ros-args \
  -p yolo_model:=$HOME/models/yolo11n_640.onnx -p yolo_size:=640 \
  -p enable_gimbal:=true -p pan_sign:=1.0 -p tilt_sign:=1.0 \
  -p pan_limit_deg:=90.0 -p tilt_min_deg:=-30.0 -p tilt_max_deg:=60.0
# 4  see what it would say (or run the speaker node if Piper is set up)
ros2 topic echo /speech
# 5  fake handle
ros2 run pace_control handle_keyboard
```

Tests:
- [ ] Hold a stop-sign picture in front of the camera → after ~1 s `/speech` says "Stop sign ahead." (only once per 30 s)
- [ ] Move it to the side → "on your left/right" matches reality (if not: flip `pan_sign`)
- [ ] Press **r** in the keyboard window → "Looking for signs.", camera looks left / ahead / right, reads your printed sign, camera returns to center
- [ ] Nothing readable around → "I could not find any readable signs."

Bonus, pace_control with the keyboard handle:
```bash
ros2 run pace_control pace_control
ros2 topic echo /speed_limit          # another window
```
- [ ] `+` / `-` change the speed limit (0.3 / 0.5 / 0.7) and `/speech` says "Pace: ..."
- [ ] `space` → limit drops to 0.01 ("Paused."), `space` again → back
- [ ] `g` twice (= "let go") → 0.01; `g` again (no sensor) → normal
- [ ] Put your hand ~0.4 m in front of the lidar → 0.01 and "Stop. Obstacle ahead." on `/speech/urgent`
- [ ] Close the keyboard window → limit drops to 0.01 within 0.5 s

---

## Results (fill in, bring back)

| Item | Result |
|---|---|
| Pi username / IP | |
| ROS on host or in Docker? container name? | |
| Waveshare workspace path | |
| Image topic name | |
| Other publisher on `/ugv/joint_states`? | |
| `pan_sign` / `tilt_sign` | |
| Pan limits (deg) / tilt limits (deg) | |
| Max camera MJPG size ≥ 15 fps | |
| 5 cm text readable up to — 640x480 / 1280x720 / 1920x1080 | |
| YOLO 640 median ms — idle / stack running | |
| YOLO 320 median ms — idle / stack running | |
| OCR median ms — 640x480 / 1280x720 | |
| Step 5 checkboxes that failed | |
