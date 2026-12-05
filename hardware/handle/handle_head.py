"""Guide-dog handle head: 3D-printed parts (CadQuery).

Sits on top of a rigid pole fixed to the robot. The user holds the GRIP; when
they lag behind or push, the grip tilts on its pivot against RUBBER BANDS
(front and back, pulling against each other), and a potentiometer on the
pivot axis measures the angle (= force). End stops limit the tilt to
+-STOP_DEG.

    .venv/bin/python hardware/handle/handle_head.py      # -> stl/*.stl + checks

All sizes in mm. Change the PARAMETERS below and re-run. MEASURE your
potentiometer, pole and heat inserts before printing (marked "MEASURE").

Coordinates (as mounted): Z = up along the pole, X = toward the robot's
front, Y = sideways (the pivot axis).
"""
import math
import os

import cadquery as cq

# ============================================================== PARAMETERS
POLE_D = 22.0            # MEASURE: pole/broom handle outer diameter
SOCKET_DEPTH = 40.0      # how far the pole goes into the head

# Clearances PER SIDE. Print fit_test_block + fit_test_pin first and adjust these.
FIT = 0.2                # turning/sliding fits: pins in pivot slots, pole, grip on post
FIT_D_RADIAL = 0.1       # pot shaft in its D-hole, round part
FIT_D_FLAT = 0.0         # ... on the flat: 0 = no rotational play (the pot must see every degree)
POT_SCREW_SLOP = 0.6     # oversized pot-bracket holes so the pot lines up with the shaft

# Pivot and lever geometry
GRIP_ABOVE_AXLE = 50.0   # hand (grip centre) above the pivot axis
BAND_PIN_ABOVE_AXLE = 25.0   # M3 screw across the lever post: the bands' inner hooks
TAIL_BELOW_AXLE = 15.0   # short tail below the pivot: hits the end stops
TAIL_W = 10.0
STOP_DEG = 20.0
LEVER_W = 20.0           # lever thickness along the axis
TRUNNION_D = 12.0        # printed pivot pins

# Rubber bands (MEASURE BAND_K: hang 0.5 kg on one band, k = 4.9 N / stretch in mm)
BAND_K = 0.4             # N/mm per band (typical office band ~0.2-0.5)
TOWER_X = 21.0           # inner face of the band towers (distance from the centre)

# Body
CHEEK_T = 7.0
BODY_HALF_X = 18.0
BASE_H = SOCKET_DEPTH + 10.0

# Grip
GRIP_D = 28.0
GRIP_LEN = 110.0
BUTTON = 6.4             # pocket for 6x6 mm tactile buttons (Aratas B3F-4005)
BUTTON_Y = [-42.0, -22.0, 22.0, 42.0]

# Potentiometer (Piher PC16SH)  -- MEASURE these!
POT_SHAFT_D = 6.0        # shaft diameter
POT_SHAFT_FLAT = 4.5     # across the flat of a D-shaft (= POT_SHAFT_D if round/knurled)
POT_SHAFT_LEN = 15.0     # from the pot's mounting face to the shaft tip
POT_BUSHING_D = 7.0      # threaded collar (0 = none: glue/screw the pot to the plate)
POT_PLATE_GAP = 4.0      # cheek outer face -> bracket plate

# Fasteners (from the hardware desk assortment)  -- MEASURE the inserts
M3_INSERT_D = 4.0        # hole for M3 brass heat insert
M3_INSERT_DEPTH = 5.5
M3_CLEAR_D = 3.4
M5_INSERT_D = 6.4        # set screws that clamp the pole

# ============================================================== DERIVED
INNER_HALF_Y = LEVER_W / 2 + 0.5
BODY_HALF_Y = INNER_HALF_Y + CHEEK_T
Z_AXLE = BASE_H + TAIL_BELOW_AXLE + TAIL_W / 2 + 3.0     # tail clears the base
CHEEK_TOP = Z_AXLE + TRUNNION_D / 2 + 1.0
CAP_H = 6.0
STOP_Z = Z_AXLE - 9.0                      # stop bars act on the tail here (bar is +-3)
_h = Z_AXLE - (STOP_Z - 3.0)               # the bar's LOWER edge is touched first
_t = math.radians(STOP_DEG)
STOP_X = (TAIL_W / 2) / math.cos(_t) + _h * math.tan(_t)   # where the tilted tail face crosses it
Z_GRIP = Z_AXLE + GRIP_ABOVE_AXLE
Z_BAND = Z_AXLE + BAND_PIN_ABOVE_AXLE
TOWER_TOP = Z_BAND + 1.5                   # band rides up to just under the lip = horizontal
Z_POT_SCREW = Z_AXLE - 8.0                 # below the cap-screw inserts in the cheek top
POST_W = 14.0
SOCKET_INSERT = POT_SHAFT_LEN - POT_PLATE_GAP - 3.0   # shaft length inside the trunnion


# ============================================================== helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cyl(r, p, d, h):
    return cq.Solid.makeCylinder(r, h, cq.Vector(*p), cq.Vector(*d))


def prism_xz(points, y0, y1):
    """Polygon in the XZ plane, extruded from y0 to y1."""
    w = cq.Workplane('XZ').polyline(points).close().extrude(y0 - y1)   # XZ extrudes toward -Y
    return w.val().translate(cq.Vector(0, y1, 0))


def union(*shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


# ============================================================== parts
def band_tower(sx, y0, y1):
    """Post on the front (sx=1) or back (sx=-1) of a cheek; bands loop round it.
    45-degree underside so it prints without supports."""
    zb = CHEEK_TOP - 22.0
    xo = TOWER_X + 6.0
    pts = [(BODY_HALF_X, zb), (xo, zb + (xo - BODY_HALF_X)), (xo, TOWER_TOP),
           (TOWER_X, TOWER_TOP), (TOWER_X, CHEEK_TOP), (BODY_HALF_X, CHEEK_TOP)]
    pts = [(sx * x, z) for x, z in pts]
    tower = prism_xz(pts, y0, y1)
    lip = box(min(sx * (TOWER_X - 1), sx * (xo + 3)), max(sx * (TOWER_X - 1), sx * (xo + 3)),
              y0, y1, TOWER_TOP, TOWER_TOP + 3)
    return union(tower, lip)


def body():
    cheeks = [(-BODY_HALF_Y, -INNER_HALF_Y), (INNER_HALF_Y, BODY_HALF_Y)]
    b = union(
        box(-BODY_HALF_X, BODY_HALF_X, -BODY_HALF_Y, BODY_HALF_Y, 0, BASE_H),
        *[box(-BODY_HALF_X, BODY_HALF_X, y0, y1, BASE_H, CHEEK_TOP) for y0, y1 in cheeks],
        *[band_tower(sx, y0, y1) for sx in (1, -1) for y0, y1 in cheeks],
        # end-stop bars between the cheeks
        box(STOP_X, STOP_X + 5, -INNER_HALF_Y, INNER_HALF_Y, STOP_Z - 3, STOP_Z + 3),
        box(-STOP_X - 5, -STOP_X, -INNER_HALF_Y, INNER_HALF_Y, STOP_Z - 3, STOP_Z + 3),
    )
    cuts = [
        cyl(POLE_D / 2 + FIT, (0, 0, -1), (0, 0, 1), SOCKET_DEPTH + 1),           # pole socket
        cyl(M5_INSERT_D / 2, (BODY_HALF_X + 1, 0, 12), (-1, 0, 0), BODY_HALF_X),  # set screws
        cyl(M5_INSERT_D / 2, (BODY_HALF_X + 1, 0, 28), (-1, 0, 0), BODY_HALF_X),
    ]
    for y0, y1 in ((-BODY_HALF_Y - 1, -INNER_HALF_Y + 1), (INNER_HALF_Y - 1, BODY_HALF_Y + 1)):
        r = TRUNNION_D / 2 + FIT                                                # open-top pivot slots
        cuts.append(cyl(r, (0, y0, Z_AXLE), (0, 1, 0), y1 - y0))
        cuts.append(box(-r, r, y0, y1, Z_AXLE, CHEEK_TOP + 1))
        yc = (y0 + y1) / 2
        for x in (-11.5, 11.5):                                                 # cap screws
            cuts.append(cyl(M3_INSERT_D / 2, (x, yc, CHEEK_TOP + 1), (0, 0, -1), M3_INSERT_DEPTH + 1))
    for x in (-12.0, 12.0):                                                     # pot bracket screws
        cuts.append(cyl(M3_INSERT_D / 2, (x, BODY_HALF_Y + 1, Z_POT_SCREW), (0, -1, 0), M3_INSERT_DEPTH + 1))
    for c in cuts:
        b = b.cut(c)
    return b.clean()


def lever():
    hy = LEVER_W / 2
    lv = union(
        cyl(11.0, (0, -hy, Z_AXLE), (0, 1, 0), LEVER_W),                                # hub
        box(-TAIL_W / 2, TAIL_W / 2, -hy, hy, Z_AXLE - TAIL_BELOW_AXLE, Z_AXLE),        # tail
        cyl(TAIL_W / 2, (0, -hy, Z_AXLE - TAIL_BELOW_AXLE), (0, 1, 0), LEVER_W),
        box(-POST_W / 2, POST_W / 2, -hy, hy, Z_AXLE, Z_GRIP + GRIP_D / 2 - 2),         # post
        cyl(TRUNNION_D / 2, (0, -hy, Z_AXLE), (0, -1, 0), BODY_HALF_Y - hy),            # pin A
        cyl(TRUNNION_D / 2, (0, hy, Z_AXLE), (0, 1, 0), BODY_HALF_Y - hy),              # pin B
    )
    # D-socket for the pot shaft in pin B: snug on the flat (no play), slightly loose round
    r = POT_SHAFT_D / 2 + FIT_D_RADIAL
    flat = POT_SHAFT_FLAT - POT_SHAFT_D / 2 + FIT_D_FLAT
    depth = SOCKET_INSERT + 1.0
    sock = cyl(r, (0, BODY_HALF_Y + 0.01, Z_AXLE), (0, -1, 0), depth).intersect(
        box(-r, flat, BODY_HALF_Y - depth, BODY_HALF_Y + 1, Z_AXLE - r, Z_AXLE + r))
    lv = lv.cut(sock)
    lv = lv.cut(cyl(M3_INSERT_D / 2, (POST_W / 2 + 0.01, 0, Z_GRIP), (-1, 0, 0), M3_INSERT_DEPTH + 1))
    lv = lv.cut(cyl(M3_CLEAR_D / 2, (0, -hy - 1, Z_BAND), (0, 1, 0), LEVER_W + 2))   # band screw
    return lv.clean()


def grip():
    r = GRIP_D / 2
    g = cyl(r, (0, -GRIP_LEN / 2, Z_GRIP), (0, 1, 0), GRIP_LEN)
    g = g.cut(box(-r, r, -GRIP_LEN, GRIP_LEN, Z_GRIP - r - 1, Z_GRIP - r + 1.5))        # flat bottom
    g = g.cut(box(-POST_W / 2 - FIT, POST_W / 2 + FIT, -LEVER_W / 2 - FIT, LEVER_W / 2 + FIT,
                  Z_GRIP - r - 1, Z_GRIP + r - 2))                                        # slot for post
    g = g.cut(cyl(2.5, (0, -GRIP_LEN / 2 + 8, Z_GRIP + 5), (0, 1, 0), GRIP_LEN - 16))     # wire channel
    g = g.cut(cyl(M3_CLEAR_D / 2, (r + 1, 0, Z_GRIP), (-1, 0, 0), r + 1 - POST_W / 2))   # M3 screw
    for y in BUTTON_Y:
        top = Z_GRIP + r
        g = g.cut(box(-BUTTON / 2, BUTTON / 2, y - BUTTON / 2, y + BUTTON / 2, top - 4, top + 1))
        g = g.cut(box(-2.5, 2.5, y - 2.5, y + 2.5, Z_GRIP + 4, top))                      # to channel
    return g.clean()


def cap():
    """Closes one open-top pivot slot; its tongue holds the trunnion down."""
    y0, y1 = INNER_HALF_Y, BODY_HALF_Y
    r = TRUNNION_D / 2 + FIT
    c = union(box(-16, 16, y0, y1, CHEEK_TOP, CHEEK_TOP + CAP_H),
              box(-r + 0.1, r - 0.1, y0, y1, Z_AXLE, CHEEK_TOP))
    c = c.cut(cyl(TRUNNION_D / 2 + FIT + 0.2, (0, y0 - 1, Z_AXLE), (0, 1, 0), y1 - y0 + 2))
    for x in (-11.5, 11.5):
        c = c.cut(cyl(M3_CLEAR_D / 2, (x, (y0 + y1) / 2, CHEEK_TOP + CAP_H + 1), (0, 0, -1), CAP_H + 2))
    return c.clean()


def pot_bracket():
    y_face = BODY_HALF_Y
    y_plate = y_face + POT_PLATE_GAP
    p = union(box(-17, 17, y_plate, y_plate + 3, Z_AXLE - 12, Z_AXLE + 12),
              cyl(4.5, (-12, y_face, Z_POT_SCREW), (0, 1, 0), POT_PLATE_GAP),
              cyl(4.5, (12, y_face, Z_POT_SCREW), (0, 1, 0), POT_PLATE_GAP))
    hole = (POT_BUSHING_D or POT_SHAFT_D) / 2 + 0.25
    p = p.cut(cyl(hole, (0, y_plate - 1, Z_AXLE), (0, 1, 0), 5))
    for x in (-12, 12):
        p = p.cut(cyl(M3_CLEAR_D / 2 + POT_SCREW_SLOP, (x, y_face - 1, Z_POT_SCREW), (0, 1, 0),
                      POT_PLATE_GAP + 5))
    return p.clean()


def fit_test_block():
    """The critical holes in one small block. Print it upright like the body."""
    W, D, H = 60.0, 24.0, 20.0
    t = box(0, W, 0, D, 0, H)
    r = TRUNNION_D / 2 + FIT
    t = t.cut(cyl(r, (11, -1, 12), (0, 1, 0), D + 2))                        # pivot pin slot
    t = t.cut(box(11 - r, 11 + r, -1, D + 1, 12, H + 1))
    rr = POT_SHAFT_D / 2 + FIT_D_RADIAL                                      # pot D-hole
    flat = POT_SHAFT_FLAT - POT_SHAFT_D / 2 + FIT_D_FLAT
    t = t.cut(cyl(rr, (28, 12, H - 10), (0, 0, 1), 11).intersect(
        box(28 - rr, 28 + flat, 12 - rr, 12 + rr, H - 10, H + 1)))
    t = t.cut(cyl(M3_INSERT_D / 2, (39, 12, H + 1), (0, 0, -1), M3_INSERT_DEPTH + 1))   # inserts
    t = t.cut(cyl(M5_INSERT_D / 2, (51, 12, H + 1), (0, 0, -1), 8))
    return t.clean()


def fit_test_pin():
    """A test pivot pin, printed lying like the lever's pins come out."""
    return cyl(TRUNNION_D / 2, (0, 0, TRUNNION_D / 2), (1, 0, 0), 25)


# ============================================================== band maths
def band_table(counts=(2, 3, 4, 5, 6)):
    """Bands pull horizontally at the band screw, front and back against each other
    (both stay stretched), so the rotational stiffness is 2 * n * k * r^2."""
    r = BAND_PIN_ABOVE_AXLE
    rows = []
    for n in counts:                    # n = bands on EACH side (front and back)
        k_rot = 2 * n * BAND_K * r * r                  # N*mm per radian
        n_per_deg = k_rot * math.radians(1) / GRIP_ABOVE_AXLE   # N at the hand per degree
        rows.append((n, 10.0 / n_per_deg, n_per_deg * STOP_DEG))
    return rows


# ============================================================== build + export
def rot_about_axle(shape, deg):
    return shape.rotate(cq.Vector(0, 0, Z_AXLE), cq.Vector(0, 1, Z_AXLE), deg)


def build(out_dir):
    os.makedirs(os.path.join(out_dir, 'stl'), exist_ok=True)
    for old in os.listdir(os.path.join(out_dir, 'stl')):          # drop parts that no longer exist
        os.remove(os.path.join(out_dir, 'stl', old))
    parts = {'body': body(), 'lever': lever(), 'grip': grip(),
             'cap': cap(), 'pot_bracket': pot_bracket(),
             'fit_test_block': fit_test_block(), 'fit_test_pin': fit_test_pin()}
    for name, shp in parts.items():
        assert shp.isValid(), f'{name} is not a valid solid'
        cq.exporters.export(shp, os.path.join(out_dir, 'stl', f'{name}.stl'), tolerance=0.05)
    return parts


def bands(angle=0.0):
    """Thin rods showing where the bands run (for pictures only)."""
    out = []
    a = math.radians(angle)
    px, pz = BAND_PIN_ABOVE_AXLE * math.sin(a), Z_AXLE + BAND_PIN_ABOVE_AXLE * math.cos(a)
    for y in (13.5, -13.5):
        for sx in (1, -1):
            x1 = sx * (TOWER_X + 3)
            length = math.hypot(x1 - px, TOWER_TOP - 1 - pz)
            d = ((x1 - px) / length, 0, (TOWER_TOP - 1 - pz) / length)
            out.append(cyl(1.2, (px, y, pz), d, length))
    return union(*out)


def assembly(parts, angle=0.0):
    """Parts placed as mounted, lever + grip tilted by `angle` degrees."""
    return [
        ('body', parts['body'], '#9aa5b1'),
        ('lever', rot_about_axle(parts['lever'], angle), '#e8a33d'),
        ('grip', rot_about_axle(parts['grip'], angle), '#3d7be8'),
        ('bands', bands(angle), '#d64545'),
        ('cap', parts['cap'], '#7a4f9c'), ('cap', parts['cap'].mirror('XZ'), '#7a4f9c'),
        ('pot_bracket', parts['pot_bracket'], '#8e5cc4'),
    ]


def check_clearances(parts):
    """Moving parts must not hit the fixed parts within the allowed tilt."""
    problems = []
    fixed = {'body': [parts['body']], 'cap': [parts['cap'], parts['cap'].mirror('XZ')],
             'pot_bracket': [parts['pot_bracket']]}
    for angle in (0.0, STOP_DEG - 1.0, -(STOP_DEG - 1.0)):
        for mname in ('lever', 'grip'):
            moving = rot_about_axle(parts[mname], angle)
            for fname, shapes in fixed.items():
                for f in shapes:
                    vol = moving.intersect(f).Volume()
                    if vol > 1.0:
                        problems.append(f'{mname} hits {fname} ({vol:.0f} mm3) at {angle:+.0f} deg')
    cap_ins = cyl(M3_INSERT_D / 2, (11.5, (INNER_HALF_Y + BODY_HALF_Y) / 2, CHEEK_TOP + 1),
                  (0, 0, -1), M3_INSERT_DEPTH + 1)
    pot_ins = cyl(M3_INSERT_D / 2, (12.0, BODY_HALF_Y + 1, Z_POT_SCREW), (0, -1, 0), M3_INSERT_DEPTH + 1)
    if cap_ins.intersect(pot_ins).Volume() > 0.01:
        problems.append('cap-screw and pot-bracket insert holes run into each other')
    beyond = rot_about_axle(parts['lever'], STOP_DEG + 1.5).intersect(parts['body']).Volume()
    if beyond < 1.0:
        problems.append(f'end stop does not stop the lever at {STOP_DEG + 1.5:.1f} deg')
    return problems


if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    parts = build(here)
    bb = parts['body'].BoundingBox()
    print(f'Body {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm, pivot {Z_AXLE:.0f} mm above its bottom, '
          f'grip centre at {Z_GRIP:.0f} mm, end stops at +-{STOP_DEG:.0f} deg')
    print(f'Pot shaft goes {SOCKET_INSERT:.1f} mm into the pivot pin (needs >= 5)')
    print(f'\nRubber bands (BAND_K = {BAND_K} N/mm each, at {BAND_PIN_ABOVE_AXLE:.0f} mm above the pivot):')
    print('  bands per side | tilt at 10 N | force at the stop')
    for n, d10, sn in band_table():
        flag = '  <- past the stop: too soft' if d10 > STOP_DEG else ''
        print(f'        {n}        |   {min(d10, 99):5.1f} deg  |   {sn:5.1f} N{flag}')
    print('  aim for ~10-15 deg at 10 N (water-bottle test decides)')
    problems = check_clearances(parts)
    print('\nClearance check:', 'OK' if not problems else '')
    for p in problems:
        print('  PROBLEM:', p)
    print(f'\nSTL files in {os.path.join(here, "stl")}')
