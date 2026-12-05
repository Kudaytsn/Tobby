#!/usr/bin/env python3
"""Check the route follower WITHOUT the robot (Mac or Pi, no ROS).

    .venv/bin/python tools/route_sim.py                       # built-in test course
    .venv/bin/python tools/route_sim.py routes/demo/path.yaml # a route recorded on the robot

Simulates a robot that starts a bit off the start mark, has noisy position and
turns slower than asked, and prints how far it strays from the route.
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'src', 'guide_nav'))
from guide_nav.route import FollowConfig, Recorder, RouteFollower, load_route  # noqa: E402


def test_course():
    """3 m straight, 90 deg left corner on the spot, 2 m, S-bend, 1.5 m."""
    rec, x, y, yaw = Recorder(0.10), 0.0, 0.0, 0.0
    legs = [(3.0, 0.0), (0.0, math.pi / 2), (2.0, 0.0), (1.5, -0.8), (1.5, 0.8), (1.5, 0.0)]
    for dist, turn in legs:
        if dist == 0.0:
            yaw += turn
            continue
        steps = int(dist / 0.01)
        for _ in range(steps):
            yaw += turn / steps
            x += 0.01 * math.cos(yaw)
            y += 0.01 * math.sin(yaw)
            rec.add(x, y, yaw)
    return rec.points


def simulate(points, cfg, dt=0.05, noise=0.02, seed=1):
    random.seed(seed)
    f = RouteFollower(points, cfg)
    x, y, yaw = points[0][0] - 0.10, points[0][1] + 0.15, points[0][2] + 0.3   # sloppy start
    w_real, worst, t = 0.0, 0.0, 0.0
    while t < 600.0:
        cmd = f.update(x + random.gauss(0, noise), y + random.gauss(0, noise),
                       yaw + random.gauss(0, 0.02))
        if cmd.state in ('done', 'off_route'):
            break
        if t > 3.0:
            worst = max(worst, cmd.xtrack)
        w_real += (0.7 * cmd.w - w_real) * min(1.0, dt / 0.2)   # skid steer: lazy, under-turns
        x += cmd.v * math.cos(yaw) * dt
        y += cmd.v * math.sin(yaw) * dt
        yaw += w_real * dt
        t += dt
    end = math.hypot(points[-1][0] - x, points[-1][1] - y)
    return cmd.state, t, worst, end


def main():
    points = load_route(sys.argv[1]) if len(sys.argv) > 1 else test_course()
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
    print(f'route: {len(points)} points, {length:.1f} m')
    state, t, worst, end = simulate(points, FollowConfig())
    print(f'result: {state} after {t:.0f} s | worst distance from route {worst:.2f} m '
          f'| stopped {end:.2f} m from the end')
    ok = state == 'done' and worst < 0.20 and end < 0.30
    print('OK' if ok else 'PROBLEM: tell Claude')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
