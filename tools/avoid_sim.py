#!/usr/bin/env python3
"""Test going round obstacles WITHOUT the robot (PC, no ROS).

    python tools/avoid_sim.py                       # all scenes on routes/demo
    python tools/avoid_sim.py objects routes/demo   # box + backpack only
    python tools/avoid_sim.py objects | walker | stopper | still | all   (-v = details, RUNS=n)

Uses the real saved map + route, a simulated LD19 lidar (rays through the map
and the props), a robot with noisy position that turns lazily (skid steer),
and the same code the robot runs (guide_nav/route.py + guide_nav/avoid.py).

Scenes (positions are metres along the taught route from START):
  objects  box 30x30 cm on the line at 2.8 m, backpack 35x25 cm at 5.3 m (BOX_AT=, PACK_AT=)
  walker   someone crosses the route at 3.0 m (random speed and side) while the robot comes
  stopper  someone walks into the route at 3.0 m and stays standing there
  still    someone stands on the route at 3.0 m from the start (looks like a post)
  close    someone crosses CLOSE in front (robot ~1 m before the crossing), slow or fast
Writes routes/<name>/avoid_<scene>.png (needs opencv) with the driven path.
"""
import math
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'guide_nav'))
from guide_nav.avoid import (SAY_AROUND, SAY_OBSTACLE, SAY_PERSON, AvoidConfig,  # noqa: E402
                             Avoider, MapGrid, RouteGeom)
from guide_nav.route import FollowConfig, RouteFollower, load_route  # noqa: E402

FRONT, HALF_W, BACK = 0.15, 0.13, 0.15   # robot box from the lidar centre (as in route.yaml)


def rect_cells(grid, centre, tangent, length, width):
    """Grid cells (rows, cols) covered by a rectangle on the floor."""
    h, w = grid.occ.shape
    n = np.array([-tangent[1], tangent[0]])
    r = max(length, width)
    xs = np.arange(centre[0] - r, centre[0] + r, grid.res / 2)
    ys = np.arange(centre[1] - r, centre[1] + r, grid.res / 2)
    X, Y = np.meshgrid(xs, ys)
    P = np.stack((X.ravel(), Y.ravel()), axis=1) - centre
    inside = (np.abs(P @ tangent) <= length / 2) & (np.abs(P @ n) <= width / 2)
    P = P[inside] + centre
    cols = ((P[:, 0] - grid.ox) / grid.res).astype(int)
    rows = h - 1 - ((P[:, 1] - grid.oy) / grid.res).astype(int)
    ok = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    return rows[ok], cols[ok]


class Lidar:
    def __init__(self, grid, beams=450, max_range=8.0):
        self.grid = grid
        self.a = np.linspace(-math.pi, math.pi, beams, endpoint=False)
        self.r = np.arange(0.12, max_range, 0.02)

    def scan(self, occ, x, y, yaw):
        g = self.grid
        h, w = occ.shape
        ang = yaw + self.a
        px = x + np.outer(np.cos(ang), self.r)
        py = y + np.outer(np.sin(ang), self.r)
        cols = ((px - g.ox) / g.res).astype(int)
        rows = h - 1 - ((py - g.oy) / g.res).astype(int)
        inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        hit = np.zeros_like(inside)
        hit[inside] = occ[rows[inside], cols[inside]]
        any_hit = hit.any(axis=1)
        first = np.argmax(hit, axis=1)
        rng = self.r[first] + np.random.normal(0, 0.01, len(first))
        return self.a[any_hit], rng[any_hit]      # robot frame angles, ranges


def props_for(scene, geom):
    """List of (kind, function t -> list of rectangles (centre, tangent, length, width))."""
    def on_route(s, side=0.0):
        p = geom.point_at(s)
        i = int(np.clip(np.searchsorted(geom.s, s) - 1, 0, len(geom.u) - 1))
        return p + side * geom.n[i], geom.u[i]

    props = []
    if scene == 'objects':
        c, t = on_route(float(os.environ.get('BOX_AT', 2.8)))
        props.append(('box', lambda now, c=c, t=t: [(c, t, 0.30, 0.30)]))
        c, t = on_route(float(os.environ.get('PACK_AT', 5.3)), 0.05)
        props.append(('backpack', lambda now, c=c, t=t: [(c, t, 0.25, 0.35)]))
    if scene in ('walker', 'stopper', 'close'):
        c, t = on_route(3.0)
        n = np.array([-t[1], t[0]])
        start = {'t': None}
        speed = {'walker': random.uniform(0.6, 1.2), 'close': random.uniform(0.4, 1.2)}.get(scene, 0.8)
        start['trigger'] = 1.9 if scene == 'close' else 1.0   # robot ~1.1 m / 2 m before the crossing
        side = random.choice((-1, 1))                 # comes from the left or the right

        def walker(now, c=c, t=t, n=n, start=start):
            if start['t'] is None:
                return []
            k = now - start['t']
            along = -1.5 + speed * k                  # from 1.5 m beside the route, across it
            if scene == 'stopper':
                along = min(along, 0.0)               # ... and stops ON the route
            pos = c + side * along * n
            swing = 0.12 * math.sin(k * 6.0) if (scene != 'stopper' or along < 0) else 0.0
            return [(pos + 0.1 * t + swing * n, t, 0.12, 0.12),     # legs side by side,
                    (pos - 0.1 * t - swing * n, t, 0.12, 0.12)]     # swinging as it walks
        props.append(('walker', walker, start))
    if scene == 'still':
        c, t = on_route(3.0)
        props.append(('person', lambda now, c=c, t=t: [(c + 0.1 * t, t, 0.12, 0.12),
                                                         (c - 0.1 * t, t, 0.12, 0.12)]))
    return props


def run(scene, folder, seed=1, verbose=False, picture=False):
    """One drive along the route. Returns (ok, one-line summary)."""
    points = load_route(os.path.join(folder, 'path.yaml'))
    grid = MapGrid.load(os.path.join(folder, 'map.yaml'))
    geom = RouteGeom(points)
    random.seed(seed)
    np.random.seed(seed)
    follower = RouteFollower(points, FollowConfig())
    avoider = Avoider(points, AvoidConfig(), grid)
    lidar = Lidar(grid)
    props = props_for(scene, geom)
    # The robot drove along the route while teaching, so it is free space: clear stray
    # map pixels there (noise / the user's leg) from the simulated WORLD (not from the map).
    world = grid.occ.copy()
    h = world.shape[0]
    for sx in np.arange(0.0, geom.s[-1], 0.03):
        px, py = geom.point_at(sx)
        c0, r0 = int((px - grid.ox) / grid.res), h - 1 - int((py - grid.oy) / grid.res)
        world[max(r0 - 3, 0):r0 + 4, max(c0 - 3, 0):c0 + 4] = False

    # start a little off the START mark (placed by hand)
    x = points[0][0] + random.uniform(-0.08, 0.08)
    y = points[0][1] + random.uniform(-0.08, 0.08)
    yaw = points[0][2] + math.radians(random.uniform(-5, 5))
    dt, t, w_real = 0.05, 0.0, 0.0
    log, trail, decision, worst_side, stops, min_clear = [], [], None, 0.0, 0, math.inf
    said, say_dist, last_status, cmd = [], [], '', None
    amcl_err, next_jump = np.zeros(3), 0.0          # AMCL: an error that jumps now and then
    while t < 150.0:
        if t >= next_jump:
            amcl_err = np.array([random.gauss(0, 0.04), random.gauss(0, 0.04), random.gauss(0, 0.03)])
            next_jump = t + random.uniform(1.5, 4.0)
        mx, my, myaw = x + amcl_err[0], y + amcl_err[1], yaw + amcl_err[2]
        # where the props are now
        occ = world.copy()
        prop_cells = np.zeros_like(occ)
        s_now = geom.s[follower.index]
        for p in props:
            if p[0] == 'walker' and p[2]['t'] is None and s_now >= p[2]['trigger']:
                p[2]['t'] = t
            for c, tan, L, W in p[1](t):
                r, cc = rect_cells(grid, np.asarray(c), np.asarray(tan), L, W)
                occ[r, cc] = True
                prop_cells[r, cc] = True
        h = occ.shape[0]
        qr, qc = np.nonzero(prop_cells)
        px = grid.ox + (qc + 0.5) * grid.res
        py = grid.oy + (h - 1 - qr + 0.5) * grid.res
        bx = np.cos(yaw) * (px - x) + np.sin(yaw) * (py - y)
        by = -np.sin(yaw) * (px - x) + np.cos(yaw) * (py - y)
        # lidar every 0.1 s: map frame with the AMCL position, odom frame smooth
        if int(round(t / dt)) % 2 == 0:
            a, rng = lidar.scan(occ, x, y, yaw)
            ok = rng > 0.2
            j = random.gauss(0, 0.01)
            xy = np.column_stack((mx + j + rng[ok] * np.cos(myaw + a[ok]),
                                  my + j + rng[ok] * np.sin(myaw + a[ok])))
            xo = np.column_stack((x + rng[ok] * np.cos(yaw + a[ok]), y + rng[ok] * np.sin(yaw + a[ok])))
            decision = avoider.update(xy, float(geom.s[follower.index]), t, xo)
            if decision.offsets is not None:
                follower.set_offsets(decision.offsets)
            if decision.say:
                said.append(decision.say)
                ahead = bx[(bx > 0) & (np.abs(by) < 0.6)]
                say_dist.append(float(ahead.min() - FRONT) if len(ahead) else float('nan'))
                log.append(f'{t:5.1f} s  SAY "{decision.say}" (prop {say_dist[-1]:.2f} m ahead)')
            if decision.status.split(' ')[0] != last_status:
                last_status = decision.status.split(' ')[0]
                log.append(f'{t:5.1f} s  {decision.status}')
        cmd = follower.update(mx + random.gauss(0, 0.01), my + random.gauss(0, 0.01), myaw)
        if cmd.state in ('done', 'off_route'):
            break
        v, w = cmd.v, cmd.w
        if decision is not None:
            if decision.stop:
                v = w = 0.0
            else:
                v, w = v * decision.factor, w * decision.factor
        # pace_control emergency stop while following (0.25 m, 18 cm strip): turning still allowed
        pr, pc = np.nonzero(prop_cells | world)
        wx = grid.ox + (pc + 0.5) * grid.res
        wy = grid.oy + (h - 1 - pr + 0.5) * grid.res
        lx = np.cos(yaw) * (wx - x) + np.sin(yaw) * (wy - y)
        ly = -np.sin(yaw) * (wx - x) + np.cos(yaw) * (wy - y)
        if v > 0 and ((lx > FRONT) & (lx < FRONT + 0.25) & (np.abs(ly) < 0.18)).any():
            if not log or 'EMERGENCY' not in log[-1]:
                hit = (lx > FRONT) & (lx < FRONT + 0.25) & (np.abs(ly) < 0.18)
                what = 'PROP' if prop_cells[pr[hit], pc[hit]].any() else 'map wall'
                log.append(f'{t:5.1f} s  pace_control EMERGENCY STOP: {what} at x {lx[hit].min():.2f} y {ly[hit][np.argmin(lx[hit])]:+.2f}, route {geom.s[follower.index]:.2f} m, detour {avoider.detour is not None}')
            stops += 1
            v = 0.0
        if len(qr):                                   # how close the robot body gets to a prop
            gap = np.hypot(np.maximum(np.abs(bx - (FRONT - BACK) / 2) - (FRONT + BACK) / 2, 0),
                           np.maximum(np.abs(by) - HALF_W, 0)) - grid.res / 2
            min_clear = min(min_clear, float(gap.min()))
        if avoider.detour is None:
            s_, d_ = geom.project(np.array([[x, y]]), geom.s[follower.index] - 0.5, geom.s[follower.index] + 0.5)
            if not np.isnan(d_[0]):
                worst_side = max(worst_side, abs(d_[0]))
        w_real += (0.7 * w - w_real) * min(1.0, dt / 0.2)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w_real * dt
        trail.append((x, y))
        t += dt

    end = math.hypot(points[-1][0] - x, points[-1][1] - y)
    n = {k: said.count(k) for k in (SAY_OBSTACLE, SAY_PERSON, SAY_AROUND)}
    want = {'objects': {SAY_OBSTACLE: 2, SAY_PERSON: 0, SAY_AROUND: 0},
            'walker': {SAY_OBSTACLE: 0, SAY_AROUND: 0},
            'close': {SAY_OBSTACLE: 0, SAY_AROUND: 0},
            'stopper': {SAY_OBSTACLE: 0, SAY_PERSON: 1, SAY_AROUND: 1},
            'still': {}}[scene]
    talk_ok = all(n[k] == v for k, v in want.items()) and (scene != 'walker' or n[SAY_PERSON] >= 1)
    if scene == 'still':      # legs together look like a post: object OR person handling is fine
        talk_ok = (n[SAY_OBSTACLE] == 1 and n[SAY_PERSON] == 0) or                   (n[SAY_OBSTACLE] == 0 and n[SAY_PERSON] == 1 and n[SAY_AROUND] == 1)
    ok = (cmd.state == 'done' and (min_clear > 0.10 or scene == 'close') and (stops == 0 or scene == 'close') and worst_side < 0.25
          and talk_ok and end < 0.35)
    dists = ' '.join(f'{d:.2f}' for d, w_ in zip(say_dist, said) if w_ == SAY_OBSTACLE)
    line = (f'{scene:8s} seed {seed:2d}: {"OK     " if ok else "PROBLEM"} {cmd.state} {t:4.0f} s | '
            f'"Be careful" x{n[SAY_OBSTACLE]}{" at " + dists + " m" if dists else ""} | '
            f'"Someone" x{n[SAY_PERSON]} | "Going around" x{n[SAY_AROUND]} | '
            f'closest {min_clear:.2f} m | emergency stops {stops} | end {end:.2f} m')
    if verbose or not ok:
        print('\n'.join(log))
    if picture:
        draw(folder, scene, grid, geom, props, trail)
    return ok, line


def draw(folder, scene, grid, geom, props, trail):
    try:
        import cv2
    except ImportError:
        return
    h, w = grid.occ.shape
    img = np.full((h, w, 3), 205, np.uint8)
    img[grid.occ] = 0
    S = 4
    img = cv2.resize(img, (w * S, h * S), interpolation=cv2.INTER_NEAREST)

    def px(p):
        return (int((p[0] - grid.ox) / grid.res * S), int((h - (p[1] - grid.oy) / grid.res) * S))
    for p in props:
        if p[0] == 'walker':
            continue
        for c, tan, L, W in p[1](0.0):
            n = np.array([-tan[1], tan[0]])
            corners = [c + a * tan * L / 2 + b * n * W / 2 for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            cv2.fillPoly(img, [np.array([px(q) for q in corners])], (40, 120, 230))
    cv2.polylines(img, [np.array([px(q) for q in geom.p])], False, (255, 160, 60), 2)
    cv2.polylines(img, [np.array([px(q) for q in trail])], False, (60, 170, 60), 2)
    xs = [px(q)[0] for q in geom.p] + [px(q)[0] for q in trail]
    ys = [px(q)[1] for q in geom.p] + [px(q)[1] for q in trail]
    m = 120
    crop = img[max(min(ys) - m, 0):max(ys) + m, max(min(xs) - m, 0):max(xs) + m]
    out = os.path.join(folder, f'avoid_{scene}.png')
    cv2.imwrite(out, crop)
    print(f'picture: {out}  (blue = taught route, green = driven, orange = props)')


def main():
    args = sys.argv[1:]
    verbose = '-v' in args
    args = [a for a in args if a != '-v']
    scene = args[0] if args and not os.path.isdir(args[0]) else 'all'
    folder = next((a for a in args if os.path.isdir(a)), os.path.join(HERE, '..', 'routes', 'demo'))
    runs = int(os.environ.get('RUNS', 10))
    scenes = ['objects', 'walker', 'stopper', 'still', 'close'] if scene == 'all' else [scene]
    total = good = 0
    for sc in scenes:
        for seed in range(1, runs + 1):
            ok, line = run(sc, folder, seed, verbose, picture=(seed == 1))
            print(line)
            total, good = total + 1, good + ok
    print(f'\n{good}/{total} runs OK')
    return 0 if good == total else 1


if __name__ == '__main__':
    sys.exit(main())
