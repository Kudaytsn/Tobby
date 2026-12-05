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

**Without ROS (do this first):** `tools/gimbal_test.py` sends the same serial
command as Waveshare's driver straight to the ESP32. Keys: `a/d` pan, `w/s`
tilt, `[`/`]` step size, `c` center, `q` quit. Keep the live stream open in
another tab to see the view.
```bash
~/doggy_venv/bin/pip install --no-index --find-links ~/pi_wheels pyserial   # once
~/doggy_venv/bin/python ~/doggy_ws/tools/gimbal_test.py
```
In ROS, `sign_reader`'s pan angle becomes X and tilt becomes Y. So:
`d` (X+) turns the camera **left** → `pan_sign: 1.0`, right → `-1.0`;
`w` (Y+) tilts **up** → `tilt_sign: 1.0`, down → `-1.0`.

**With ROS (later):** start Waveshare's driver (it turns `/ugv/joint_states` into gimbal commands):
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

## Step 6 — Pace matching: robot follows the user's walking speed (rear lidar)

`pace_control` finds the user's legs in a zone **behind** the robot (0.3–1.4 m
back, ±0.5 m to the side), learns their normal distance when it first sees
them, and then: user falls behind → slower, then wait; user catches up →
faster again; user gone → stop. Code: `src/pace_control/pace_control/follow.py`.

**Without ROS** (lidar only, robot doesn't move, any power is fine):
```bash
~/doggy_venv/bin/python ~/doggy_ws/tools/lidar_test.py --follow
```
Map: http://192.168.50.5:8001 — blue box = user zone, yellow circles = legs,
magenta circle = locked user, thin line = learned distance. Terminal prints
`follow: user 0.72 m (natural 0.70, lag +0.02) -> 0.50 m/s in step`.

- [ ] Stand behind the robot (where the handle would be) → `*** user FOUND ***`
- [ ] Step back slowly → lag grows, speed drops, at ~+0.35 m: `waiting for user` (0 m/s)
- [ ] Step closer again → speed back up (`user pushing` above 0.5)
- [ ] Someone walks past at the side → stays locked on you
- [ ] Walk away out of the box → `*** user LOST ***` within ~0.6 s
- [ ] Pole/handle or robot parts show yellow circles while nobody is there? → raise `zone_min`

**With ROS:** `ros.sh dog`, then `bash ~/doggy_ws/tools/ros.sh ros2 topic echo /pace/status`.
The speech says "I have you. Ready." / "I lost you. Please hold the handle."
(⚠ in ROS the lidar angle may differ, see the lidar row in "Re-tuning later":
if the user is only found when standing in front, `lidar_yaw_offset_deg` is wrong.)

---

## Step 7 — Obstacle zone: only things IN THE PATH count

pace_control now ignores the robot itself (grey box) and everything beside or
behind it. It only reacts to points in the **cyan corridor** straight ahead
(robot width + margin, 2 m long). Distances are from the robot's **front edge**:
stop at 0.4 m, slow from 1.2 m. "Stop. Obstacle ahead." goes to `/speech/low`, so it
is **dropped while a sign is being read** (set `urgent_warnings: true` to make it interrupt).

1. `ros.sh dog`, second tab: `bash ~/doggy_ws/tools/ros.sh python3 /home/ws/doggy_ws/tools/scan_check.py`
   box ~0.5 m straight in front → note `lidar_yaw_offset_deg`; box to the LEFT → angle goes UP ~90.
   Put the value in `pace_control.yaml`, rsync, restart.
2. Measure from the lidar centre: to front bumper, to rear edge, half the width →
   `robot: front / back / half_width` in `pace_control.yaml`.
3. `bash ~/doggy_ws/tools/ros.sh python3 /home/ws/doggy_ws/tools/ros_webview.py`, open `:8001`:
- [ ] Hand in front → appears at the top, inside the cyan box, red circle on it
- [ ] Hand beside / behind the robot → no red circle, status stays GO
- [ ] Nothing near → no red circle (mount posts / cables are inside the grey box)
- [ ] Press Y while something is in front → the sign is read, the obstacle sentence does not cut in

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

---

## Re-tuning later

All sign_reader numbers live in `src/guide_dog_bringup/config/sign_reader.yaml`.
Values marked `[MEASURED]` were tuned on 2026-12-05 with **only the camera
running**. Re-check them at each of these points:

| When | What to re-check | How |
|---|---|---|
| Nav2 + lidar running | YOLO ms (was 253 ms on 2 cores) | live stream top bar, or `--bench 20` while the stack runs. > 350 ms → `rate: 1.0` or `yolo_threads: 3` |
| Robot driving | `min_sharpness` (standing still ≈ 330) | live stream while driving slowly: note `sharp` values; set threshold just below typical driving value |
| Speaker (Piper) running | YOLO ms again | Piper uses CPU while talking |
| Gimbal enabled | `pan_sign`, `tilt_sign`, limits, `camera_hfov_deg` | Step 2 |
| ROS running | Lidar front in ROS → `pace_control` `lidar_yaw_offset_deg` | Raw LD19 front is **88°, clockwise, not mirrored** (measured). The ROS driver may convert angles: run `tools/scan_check.py` (Step 7) |
| Outdoors, real signs | `yolo_confidence`, detection distance | real stop signs are ~75 cm wide, much bigger than a phone screen |

| Measured so far | Value |
|---|---|
| Camera only, 1280x720 | 30 fps |
| YOLO 320 (all cores) | ~10 fps, only sees signs up close |
| YOLO 640, 2 cores | 253 ms/frame, sees signs much farther |
| Sharpness, standing still | ~330 |
| LD19 raw front angle | 88° (right side = 178° → clockwise, not mirrored) |
| LD19 self-hits | readings at 0.02 m (robot itself) → ignore < 0.10 m (`min_range`) |
