# Following a learned course (teach and repeat)

Keep this open offline, like `TESTING.md`. Fill in **Results** at the bottom and bring it back.

**How it works.** You drive the course once with the joystick. Meanwhile the
lidar + wheel odometry build a map (Waveshare's `slam_gmapping`, the same node
their mapping tutorial uses) and `route` records where the robot went, one point
every 10 cm. Later AMCL (the localisation from Waveshare's auto-navigation
tutorial) finds the robot in that map and `route` steers along the recorded
points. It does not plan its own way: it repeats exactly what you drove.
Driving commands go through `pace_control`, so the 0.4 m obstacle hard stop and
"Stop. Obstacle ahead." still work, and moving the joystick always takes over.

Not used from Waveshare's tutorial: the Nav2 planner / TEB / DWA part. It would
pick its own path around things; a guide dog should stay on the taught line.

**Nothing here has run on the robot yet.** The route logic is tested in
simulation on the Mac (`tools/route_sim.py`); the ROS parts are untested.

---

## Step 0 — Mac tab: copy the code, rebuild

```bash
cd ~/Desktop/"doggy "
.venv/bin/python tools/route_sim.py            # should end with OK
rsync -avz src tools docs ws@192.168.50.5:~/doggy_ws/
```
**Pi tab** (ssh ws@192.168.50.5):
```bash
bash ~/doggy_ws/tools/ros.sh setup             # rebuild: there is a new node
bash ~/doggy_ws/tools/ros.sh ros2 pkg executables slam_gmapping
bash ~/doggy_ws/tools/ros.sh ros2 pkg executables nav2_amcl
bash ~/doggy_ws/tools/ros.sh ros2 pkg executables nav2_map_server
bash ~/doggy_ws/tools/ros.sh ros2 pkg executables nav2_lifecycle_manager
```
Each of the four must print at least one line. Write down any that prints nothing.

---

## Step 1 — Calibration (15 min, on the floor of the real course)

Pi tab 1: `bash ~/doggy_ws/tools/ros.sh dog camera:=false sign_reader:=false`
Pi tab 2: `bash ~/doggy_ws/tools/ros.sh odom` (Ctrl-C and start again = back to 0)

| # | Do this | Good | Write down |
|---|---|---|---|
| 1 | Tape 2.00 m on the floor. Drive straight along it with the joystick. | `forward` 1.90 – 2.10 | the number |
| 2 | Mark the robot's heading on the floor. Turn on the spot 2 full turns to the left, stop on the mark. | `turned` 650 – 790 | the number (skid steer slips, expect it to be off) |
| 3 | Same, 2 turns to the right. | −650 … −790 | the number |
| 4 | Drive 3 m straight, hands off the turn stick. | `turned` stays within ±5 | the number, and which way the robot really drifted |
| 5 | Slowest turn that really turns the robot (tab 3, Ctrl-C to stop): `bash ~/doggy_ws/tools/ros.sh ros2 topic pub -r 10 /cmd_vel_nav geometry_msgs/msg/Twist "{angular: {z: 0.5}}"` then 0.7, 0.9, 1.2 | turns smoothly at 0.9 | lowest value that turns → `rotate_speed` |
| 6 | Slowest forward that moves: same with `"{linear: {x: 0.10}}"`, then 0.15, 0.2. Also try 0.3 and read `speed` in tab 2. | moves at 0.12, shows about 0.30 | lowest value that moves → `min_speed`; speed shown at 0.3 |
| 7 | Tape measure, from the lidar's centre: to the front bumper, to the rear edge, half the width. | | three numbers → `robot:` in `pace_control.yaml` |
| 8 | Gamepad: `bash ~/doggy_ws/tools/ros.sh ros2 topic echo /joy`, press A. | `buttons` index 0 becomes 1 | the index if not 0 → `joy_start_button` |

Lidar direction needs no new calibration: Waveshare's robot model has the lidar
turned 90°, you measured 88°, so the map and the brake agree.

What I do with the numbers: 1–4 decide whether wheel odometry is good enough or
whether I switch the heading to the IMU / laser odometry; 5–6 go into
`src/guide_dog_bringup/config/route.yaml`.

---

## Step 2 — Teach the course

1. Put a tape cross on the floor = **START mark**. Robot on it, facing the way
   the course begins. Every later run starts exactly here, facing the same way
   (within about 20 cm and 15°).
2. Pi tab 1: `bash ~/doggy_ws/tools/ros.sh teach` (name `demo`; another course: `ros.sh teach hall`)
3. Pi tab 2: `bash ~/doggy_ws/tools/ros.sh route` → `RECORDING 0 points ...`
4. Wait 5 s, then drive the course with the joystick:
   - slowly (gear low), smooth turns, **never reverse**, no spinning on the spot more than needed
   - drive the line you want the blind user's robot to take: middle of corridors, wide around corners
   - you walk **behind** the robot, at least 1 m back; nobody else near it (people end up as walls in the map)
   - doors, chairs, boxes as they will be in the demo
5. At the end stop. **Before stopping tab 1**, in Pi tab 3:
   `bash ~/doggy_ws/tools/ros.sh save` → must end with `SAVED: map + route`
6. Ctrl-C in tab 1.
7. Mac tab: look at it.
   ```bash
   cd ~/Desktop/"doggy "
   rsync -avz ws@192.168.50.5:~/doggy_ws/routes .
   .venv/bin/python tools/route_plot.py routes/demo && open routes/demo/route.png
   .venv/bin/python tools/route_sim.py routes/demo/path.yaml
   ```
   Good map: walls are thin single straight lines, the blue route sits in free
   (white) space. Doubled or bent walls → teach again, slower.

---

## Step 3 — Follow it

1. Robot on the START mark, same direction. Lift nothing, hold nothing: wheels free.
2. Pi tab 1: `bash ~/doggy_ws/tools/ros.sh follow`
3. Pi tab 2: `bash ~/doggy_ws/tools/ros.sh route`
   → `no position yet` for a few seconds, then it says "Route ready." and shows `waiting for A / start`.
4. Gamepad **A** (or tab 3: `ros.sh go`) → "Starting the route."
   **A** again = pause. Joystick = you drive; let go and after 1 s it continues.
5. First run: walk next to it with the gamepad in hand.

Checks:
- [ ] stays within ~15 cm of the taught line (`... m off` in tab 2)
- [ ] box in the way → stops at 0.4 m, "Stop. Obstacle ahead.", drives on when it is removed
- [ ] ends with "We have arrived." within ~20 cm of the taught end
- [ ] Y button still reads signs on the way
- [ ] carry it 1 m sideways → "I am off the route. Stopping."

New line through the same rooms without re-mapping: `ros.sh record`, drive from
the START mark, Ctrl-C when done (the old route is kept as `path.yaml.bak`).

---

## If it goes wrong

| You see | Likely cause | Try |
|---|---|---|
| `no position yet` forever in follow | AMCL not running or no start pose | read tab 1 for red lines, copy them into Results |
| drives beside the line, constant offset | not on the START mark / turned | re-place the robot, restart `follow` |
| good on straights, lost after corners | wheel slip when turning | in `amcl.yaml` set `alpha1` and `alpha2` to 0.4; teach with wider turns |
| wobbles left-right | `lookahead` too small | 0.45 |
| cuts corners | `lookahead` too big | 0.30 |
| stands still humming at corners | `rotate_speed` too low | calibration row 5 |
| long empty corridor or glass walls: position slides along | lidar sees nothing that changes | put a few boxes along the way before teaching |
| `save` says NOT complete | map topic not received | drive 20 cm and run `ros.sh save` again |

Config edits are picked up after `rsync` + restart (no rebuild needed).

---

## Results (fill in, bring back)

| Item | Result |
|---|---|
| Step 0: package that printed nothing | |
| 1 forward at 2.00 m | |
| 2 / 3 turned after 2 turns left / right | |
| 4 turned after 3 m straight, real drift | |
| 5 lowest turn value that turns | |
| 6 lowest forward value that moves / speed shown at 0.3 | |
| 7 lidar centre → front, rear, half width (cm) | |
| 8 A button index | |
| Course: length, floor (carpet / smooth), narrowest gap, glass or long empty corridor? | |
| Follow: typical `m off`, where it was worst | |
| Follow: distance from the taught end | |
| Checks that failed | |
| Red error lines from tab 1 (teach / follow) | |

Also bring back the folder `routes/` (Step 2.7 copies it to the Mac).
