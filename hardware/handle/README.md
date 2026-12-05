# Handle head: grip with pull sensor

The user holds the grip like a guide-dog harness handle. The head sits on top
of a **rigid pole** fixed to the robot. When the user lags behind, the grip
tilts back; when they push, it tilts forward. **Rubber bands** in front and
behind pull against each other and bring it back to the centre, and a
**potentiometer** on the pivot measures the tilt angle, which tells us the force.

![cut through the middle](preview_section.png)

Why the pivot is at the top: a pivot at the bottom of a long pole would need
springs of ~500 N. At the top the lever is only 5 cm long, so ~20 N is enough,
which rubber bands can do.

**Status:** designed and checked in software (moving parts don't hit anything,
the end stops work at ±20°). **Not printed yet.**

## Parts

| Part | Qty | Print orientation | Notes |
|---|---|---|---|
| `fit_test_block`, `fit_test_pin` | 1 | as exported | **Print first**, see below |
| `body.stl` | 1 | upright (pole socket down) | 103 mm tall. Band towers have 45° undersides: no supports |
| `lever.stl` | 1 | upright, as mounted (tail down, post up) | Light supports under the pivot pins if your printer sags |
| `grip.stl` | 1 | flat side down | |
| `cap.stl` | 2 | flat top down, tongue up | Same part for both sides |
| `pot_bracket.stl` | 1 | plate flat on the bed | |

**Material:** PETG preferred (PLA is OK here now that no part flexes). 4 walls, 30 % infill.

## Fit test first (~15 min)

Print `fit_test_block` + `fit_test_pin` with the same printer, material and
settings as the real parts:

| Test | Good fit | If not, change (in `handle_head.py`) |
|---|---|---|
| Test pin in the open slot | turns freely, almost no wobble | `FIT` (0.2) |
| Pot shaft in the D-hole | snug: **no turning play** at all, push-in by hand | `FIT_D_FLAT` (0.0), `FIT_D_RADIAL` (0.1) |
| Heat inserts | melt in straight, hold firmly | `M3_INSERT_D` (4.0), `M5_INSERT_D` (6.4) |

## Hardware

From the hardware desk form: Raspberry Pi Pico 2 WH, Piher PC16SH
potentiometer, 4× B3F-4005 push buttons, 7× M3 + 2× M5 heat inserts,
M3 screws (6× 8–10 mm, **1× ~30 mm + nut** as the band screw), 2× short M5
screws (pole set screws), wire.

Not from the desk: **rubber bands** (see below), a **pole** (broom handle,
22 mm by default, 0.8–0.9 m long), and a way to fix the pole to the robot.

## Measure before printing (`handle_head.py`, top of the file)

| Parameter | What | Default |
|---|---|---|
| `POLE_D` | pole outer diameter | 22 mm |
| `POT_SHAFT_D`, `POT_SHAFT_FLAT` | pot shaft diameter, and across its flat (D-shaft). Round/knurled: set both equal | 6 / 4.5 mm |
| `POT_SHAFT_LEN` | pot mounting face to shaft tip | 15 mm |
| `POT_BUSHING_D` | threaded collar around the shaft (0 if none) | 7 mm |
| `M3_INSERT_D`, `M5_INSERT_D` | hole size for your heat inserts | 4.0 / 6.4 mm |
| `BAND_K` | your rubber band's stiffness (below) | 0.4 N/mm |

Then run `.venv/bin/python hardware/handle/handle_head.py`. It rebuilds all STL
files, re-runs the checks and prints how many bands you need.
`render_preview.py` redraws the pictures.

## Rubber bands

The bands go from the **M3 screw across the lever post** (its two ends stick
out on both sides) to the **towers** at the front and back of the body. They
ride up under the towers' lips, so they pull horizontally.

**Size:** the gap from the screw to a tower is ~21 mm, so a band looped round
both is ~45 mm around. Small bands (hair ties, small office bands) fit. Longer
bands: wrap them twice, or move the towers out with `TOWER_X`.

**Every band must stay stretched**, even on the slack side at full tilt: at
rest each band needs **at least ~9 mm of stretch**, or the handle goes floppy
near the end stops.

**How many:** measure one band's stiffness: hang 0.5 kg (a half-full water
bottle) on it and measure how much it stretches. `BAND_K = 4.9 / stretch_in_mm`.
Put that in the script; it prints a table like this (for 0.4 N/mm):

| Bands per side (front and back each) | Tilt at 10 N |
|---|---|
| 3 | 19° (nearly on the stop) |
| 4 | 14° |
| 5 | 11° |

Aim for **10–15° at 10 N** (hang a 1 kg bottle on the grip, pulling backward).
Spread the bands over both screw ends. Bands slowly weaken: **re-check and
recalibrate now and then**, and replace them when they look worn.

## Assembly

1. Press the heat inserts in with a soldering iron: 4× M3 in the cheek tops
   (caps), 2× M3 in the pot-bracket side, 1× M3 in the lever post (grip),
   2× M5 in the body's side (pole set screws).
2. Push the ~30 mm M3 screw through the hole in the lever post and fit the nut.
3. Drop the lever in from the top: the pins drop into the open slots.
4. Screw on both caps. The lever must swing freely to the stops (±20°).
5. Mount the pot in the bracket. Push its shaft into the D-hole of the pin,
   then put the bracket screws in **loosely**: the holes are oversized so the
   pot can centre itself on the shaft. Swing the lever a few times, then
   tighten. **The pot must not carry the lever**, only turn.
6. Hook the bands from the screw ends to the towers, the same number front and
   back. The grip should stand straight up at rest.
7. Buttons into the grip pockets, wires through the channel, down along the
   lever post (zip ties). Slide the grip onto the post and add the M3 screw.
8. Slide the head onto the pole and tighten the M5 set screws.

**Watch the fingers:** the bands run ~10 mm below the grip. If fingers touch
them, raise `GRIP_ABOVE_AXLE` (the band numbers change, so re-run the script).

## Wiring to the Pico (for the software)

| From | To Pico |
|---|---|
| Pot outer pin 1 | 3V3 |
| Pot outer pin 2 | GND |
| Pot middle pin (wiper) | GP26 (ADC0) |
| Each button | one GPIO (GP2–GP5) + GND (internal pull-up) |

The Pico connects to the robot's Pi with one USB cable down the pole.
