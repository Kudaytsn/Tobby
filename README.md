# Toby: a robot guide for blind people

Toby is a small robot that does the job of a guiding assistant for a blind or
visually impaired person. The person holds Toby's handle and walks behind it.
Toby leads them along a known route from **point A to point B**. On the way it:

- goes around objects in the way and warns: *"Be careful, obstacle ahead."*;
- waits for people who walk past: *"Someone walking by."*;
- reads signs, posters and labels around it on request: *"Sign says: EXIT."*;
- explains everything it does by voice, so the user always knows why it moves or stops.

**Safety comes first.** Toby only walks while the user actively holds the walk
button. If they let go, for example because they trip, fall or lose the handle,
Toby stops at once.

![The taught demo route on the saved map](routes/demo/route.png)

---

## How to use Toby

Toby is controlled with one gamepad. In this prototype the gamepad stands in for
the guide handle.

| Button | What it does | What Toby says |
|---|---|---|
| *(switch on)* | Starts by itself after about 1-2 min and finds its position on START | "Route ready." |
| **B** | "I have put you back on START": re-checks its position (about 3 s) | "Back at start. Press A to go." |
| **A** | Start the route / pause it | "Starting the route." / "Paused." |
| **RT** (hold) | **Walk.** Toby only moves while RT is held | "Let's go." |
| RT released | **Stops immediately** | "Handle released. Stopping." |
| **Y** | Look around once for text and read it. Press Y again to stop | "Looking for signs." … "Sign says: …" … "Done looking." |

**A normal run:**
1. Put Toby on the START mark, facing along the route.
2. Press **B** and wait for "Back at start. Press A to go." (after switching on: "Route ready.").
3. Press **A**, then **hold RT** and walk behind Toby.
4. Toby says "We have arrived." at point B.

If Toby is clearly not on START (more than 50 cm away or turned more than 60°),
it does not start. It says: *"Please check my start position, then press B."*

The joystick sticks are ignored while the route runs, so nobody can steer Toby by
accident.

---

## Safety

A guide that walks a blind person into danger is worse than no guide, so Toby has
several safety layers that work independently of each other:

1. **Hold to walk (dead man's switch).** The route only drives while RT is held.
   Letting go stops the wheels in the same control cycle (20 Hz) and Toby says why.
2. **It never stops silently.** Every stop comes with the reason: a person, an
   obstacle, a lost position, the released handle. If it has to wait, it repeats
   the reason every 8 seconds, so the user is never left wondering.
3. **People get priority.** A person in the way is never driven around straight
   away. Toby stops and waits, and only goes around if the person stays standing
   for 3 seconds.
4. **Emergency brake.** Independent of the route logic, a second program
   (`pace_control`) blocks forward driving if anything is closer than 25 cm in
   front. It also blocks if the lidar stops sending data.
5. **Safe start.** Before the run, Toby checks its position against the map
   while standing still. It refuses to start if it is not on START, instead of
   heading off in a wrong direction.
6. **Stops if lost.** No position for 2 s → "I lost my position. Waiting."
   More than 80 cm off the route → "I am off the route. Stopping."
7. **Walking pace.** 0.3 m/s on straight parts, slower in curves, before
   obstacles and before the goal.
8. **Detours keep away from walls.** A way around an obstacle is only used if
   it keeps 30 cm from the walls of the map and 25 cm from the obstacle.

---

## Hardware

| Part | Used for |
|---|---|
| **Waveshare UGV Rover** (6 wheels, ESP32 motor controller, pan-tilt camera mount) | Robot base: driving, wheel odometry, moving the camera |
| **Raspberry Pi 5** | Runs all of our software |
| **LDROBOT LD19 2D lidar** (360°, 10 Hz) | Map building, finding its position, obstacle and people detection, emergency brake |
| **USB camera on the pan-tilt gimbal** | Reading signs and text (1280×720) |
| **USB speaker** | Voice output |
| **Gamepad** | Prototype of the guide handle (walk / start / reset / read buttons) |

---

## How it works

### 1. Teach and repeat: a fixed route from A to B

Toby does not plan its own way. A guide should take the **same, known, safe
route** every time, not a new shortcut. So the route is taught once and then
repeated exactly.

- **Teach:** we drive the route once by joystick. While we drive, **GMapping**
  (`slam_gmapping`) builds a 2D map of the room from the lidar and wheel
  odometry, and our `route` node records the robot's position every 10 cm.
  Map and route are saved to `routes/demo/` (`map.pgm`, `map.yaml`, `path.yaml`).
- **Repeat:** **AMCL** (Nav2's Adaptive Monte Carlo Localisation, a particle
  filter with 1500 particles) finds the robot in the saved map by matching the
  live lidar scan against it. Our follower then steers along the recorded points
  with **pure pursuit**. It aims at a point 35 cm further along the route and
  turns on the spot at sharp corners.
- **Start:** Toby tells AMCL "I am on START, give or take 30 cm / 25°". It then
  lets AMCL correct the position 12 times from the lidar while standing still,
  before it says it is ready.

### 2. Obstacles and people (lidar)

Our own module (`src/guide_nav/guide_nav/avoid.py`) runs on every lidar scan,
10 times per second:

1. **What is new?** Lidar points that belong to walls of the saved map are
   ignored. Only things that are **not in the map** count, and only if they are
   in a 60 cm wide strip along the route, up to 1.6 m ahead.
2. **Grouping.** Neighbouring points are grouped into blobs: a box, a backpack,
   a leg.
3. **Person or object?** Each blob is tracked over time in the odometry frame,
   which does not jump when the position estimate is corrected. It counts as a
   **person** if it moves (fast or slowly but steadily), or if it shows the
   typical shape of **two legs** in most recent scans. It counts as an
   **object** only if it stands still. While Toby is not sure yet (under one
   second), it slows down and stays quiet, so it does not call a person an obstacle.
4. **Reaction:**
   - **Object** → at 1.3 m ahead (always the same distance): *"Be careful,
     obstacle ahead."* Toby plans a detour. The route is shifted sideways around
     the object on the side with room, with smooth curves out and back, and
     returns to the taught line afterwards. If more of the object comes into
     view while passing, the detour grows. **The taught route itself is never
     changed.**
   - **Person** → *"Someone walking by."* Toby stops and waits. If they walk on,
     Toby continues. If they stand still for 3 s, *"Going around."* and it
     goes around them like an object.
   - **No room on either side** → Toby waits and says so.

### 3. Reading signs (camera + gimbal)

When Y is pressed, the camera looks around in one pass: **left → middle →
right**, at two heights each. The low height covers things at Toby's own height
(boxes); the high one covers posters, T-shirts and signs on walls, such as EXIT
over a door. That is about 90° to each side and from Toby's height up to about
55° upwards.

1. At each position a fast **text detector** checks the picture.
2. If it finds text, the gimbal **turns to centre it**. Toby then reads it from
   two sharp pictures and keeps only text that was read in a stable way.
3. It says *"Sign says: …"*, then scans on. Each text is said once.
4. At the end it looks ahead again and says *"Done looking."* (or *"I could not
   find any readable signs."*).

### 4. Voice

All sentences are generated offline on the Pi with the **Piper** text-to-speech
engine. Fixed sentences are made at start-up and cached, so they play
instantly. Safety messages ("Handle released. Stopping.") cut off whatever is
being said.

### How the parts talk to each other

```
 gamepad ──► route ────────► pace_control ──► Waveshare driver ──► wheels
 (A/B/RT)    │ follows the     (emergency        (ESP32)
             │ taught route,    brake 25 cm)
 lidar ──────┤ avoid.py:
 (LD19)      │ objects/people
             ▼
 AMCL ◄── map         speaker ◄── all nodes (/speech)
                         ▲
 camera ──► sign_reader ─┘──► gimbal (pan / tilt)
 gamepad (Y)
```

---

## Software and open-source components

Everything runs on **ROS 2 Humble**, inside Waveshare's Docker container on the
Raspberry Pi 5. Everything runs **offline on the robot**; no cloud service is used.

**Open-source software and models we use:**

| Component | Used for |
|---|---|
| [ROS 2 Humble](https://docs.ros.org/en/humble/) | Robot framework: nodes, topics, transforms |
| [Waveshare `ugv_ws`](https://github.com/waveshareteam/ugv_ws) (`ugv_bringup`, `ugv_driver`) | Robot base driver, odometry, gimbal commands, joystick teleop |
| LDROBOT `ldlidar` ROS 2 driver | LD19 lidar data (`/scan`) |
| GMapping (`slam_gmapping`, ROS 2 port) | Building the map while teaching |
| [Nav2](https://navigation.ros.org/) `nav2_amcl`, `nav2_map_server`, `nav2_lifecycle_manager` | Localisation in the saved map, loading / saving maps |
| [RapidOCR](https://github.com/RapidAI/RapidOCR) (`rapidocr_onnxruntime`) with [ONNX Runtime](https://onnxruntime.ai/) | Text detection and recognition. RapidOCR runs the **PaddleOCR (PP-OCR)** detection and recognition models in ONNX format |
| [Piper](https://github.com/rhasspy/piper) with the voice **`en_US-lessac-medium`** | Offline text-to-speech |
| [OpenCV](https://opencv.org/), [NumPy](https://numpy.org/), `cv_bridge`, PyYAML | Image handling, maths, configuration |

**Written by us** (all in `src/`):

| Package | What it does |
|---|---|
| `guide_nav` | `route.py` route recorder + pure pursuit follower · `avoid.py` object / person detection and detours · `route_node.py` buttons, start checks, hold-to-walk, voice messages |
| `pace_control` | Emergency brake between the route follower and the wheels; locks out the joystick sticks while the route runs |
| `sign_reader` | Camera node, gimbal scan, text detection → centring → reading |
| `speaker` | Piper TTS with a phrase cache, urgent / normal / low priority queues, sound output |
| `guide_dog_bringup` | Launch files and all settings (`config/*.yaml`) |
| `guide_dog_interfaces` | Message for the future physical handle (buttons, grip force) |

All settings, such as distances, speeds, waiting times and scan angles, are in
`src/guide_dog_bringup/config/` with a comment on each line.

---

## Testing

The obstacle logic was tested in a **simulator we wrote** (`tools/avoid_sim.py`).
It uses the real map and the real taught route, with a simulated lidar,
simulated position errors (like AMCL's) and the emergency brake. It runs these scenes:

| Scene | Expected | Result |
|---|---|---|
| `objects`: box at 2.8 m and backpack at 5.3 m on the route | "Be careful" twice, goes around both, back on the route | 20/20 runs OK, plus 45 runs with the objects at other positions |
| `walker`: someone crosses 2 m ahead | "Someone walking by." only, no detour | 20/20 |
| `close`: someone crosses close in front, slow or fast | "Someone walking by." only, never "obstacle" | 40/40 |
| `stopper`: someone walks in and stays | waits 3 s, "Going around." | 20/20 |
| `still`: a person standing on the route | handled safely | 20/20 |

Each run also draws a picture of the driven path (`routes/demo/avoid_<scene>.png`:
blue = taught route, green = driven, orange = obstacles). `tools/route_sim.py` tests route
following without obstacles. The remaining scripts in `tools/` are the hardware
tests we used: lidar orientation, gimbal directions, speaker, odometry, sign
reading on photos.

```bash
python tools/avoid_sim.py all        # all scenes (RUNS=20 for 20 runs each, -v for details)
python tools/route_sim.py
```

---

## Running it on the robot

On the Raspberry Pi (outside Docker), everything goes through `tools/ros.sh`:

```bash
bash ~/doggy_ws/tools/ros.sh setup          # once: install libraries + build
bash ~/doggy_ws/tools/ros.sh autostart on   # start the demo by itself at every boot
bash ~/doggy_ws/tools/ros.sh update         # after code changes: build + restart the demo
bash ~/doggy_ws/tools/ros.sh teach          # teach a new route by joystick (map + route)
bash ~/doggy_ws/tools/ros.sh save           # (second terminal, before stopping teach) save it
bash ~/doggy_ws/tools/ros.sh follow         # follow the route with a terminal open
```

The demo writes its log to `~/doggy_ws/demo.log`. Every decision is logged: start
checks, obstacles, people, emergency stops, RT pressed and released.

---

## Limitations and next steps

- **Fixed routes only.** Toby repeats routes it was taught; it does not find
  its own way to a new place.
- **2D lidar.** It sees at one height, about 20 cm above the floor. Things that
  hang over (a table top, an open window) or very flat things are not seen.
  A depth camera (the rover supports an OAK-D Lite) would close this gap.
- **Text reading** works best for large, clear text within about 3 m. Small
  print or crumpled T-shirts are often missed.
- **The handle** is a gamepad for now. The next step is the physical handle with
  buttons and a grip-force sensor; its message type already exists
  (`guide_dog_interfaces/HandleState`).
