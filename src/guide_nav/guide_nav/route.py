"""Teach-and-repeat route logic. No ROS here (used by route_node and
tools/route_sim.py, so it can be tested on the Mac).

A route is a list of (x, y, yaw) poses in the MAP frame, one every `spacing`
metres, recorded while the robot is driven along the course by hand.

    Recorder       keeps a pose each time the robot has moved `spacing` m
    RouteFollower  pure pursuit: aims at the point `lookahead` m further along
                   the route, turns on the spot when that point is far off to
                   the side (sharp corners), slows down before the end

Robot frame: x = forward, y = left. Angles in radians, counter-clockwise.
"""
import math
import os
from dataclasses import dataclass

import yaml


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def save_route(path, points, frame='map'):
    data = {'frame': frame,
            'points': [[round(float(x), 3), round(float(y), 3), round(float(yaw), 3)]
                       for x, y, yaw in points]}
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=None)
    os.replace(tmp, path)   # never leaves a half-written file


def load_route(path):
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    return [(float(p[0]), float(p[1]), float(p[2])) for p in data.get('points') or []]


class Recorder:

    def __init__(self, spacing=0.10):
        self.spacing = spacing
        self.points = []

    def add(self, x, y, yaw):
        """True if this pose was kept."""
        if self.points:
            px, py, _ = self.points[-1]
            if math.hypot(x - px, y - py) < self.spacing:
                return False
        self.points.append((x, y, yaw))
        return True

    def length(self):
        return sum(math.hypot(b[0] - a[0], b[1] - a[1])
                   for a, b in zip(self.points, self.points[1:]))


@dataclass
class FollowConfig:
    speed: float = 0.30             # m/s on straight parts
    lookahead: float = 0.35         # m along the route to the point it aims at
    max_turn: float = 1.2           # rad/s while driving
    rotate_in_place_deg: float = 40.0   # aim point further off than this -> turn on the spot
    rotate_done_deg: float = 15.0   # ... until it is within this
    rotate_speed: float = 0.9       # rad/s on the spot (skid steer needs a decisive turn)
    goal_tolerance: float = 0.15    # m of route left that counts as "arrived"
    slow_radius: float = 0.6        # m before the end: start slowing down
    min_speed: float = 0.12         # m/s, slowest it creeps (below this the wheels stall)
    off_route: float = 0.8          # m away from the route -> stop (lost / carried away)
    search_ahead: float = 1.5       # m of route searched for "where am I" (never backwards)


@dataclass
class Command:
    v: float = 0.0          # m/s forward
    w: float = 0.0          # rad/s, left = +
    state: str = 'drive'    # drive | turn | done | off_route
    index: int = 0          # route point the robot is at
    xtrack: float = 0.0     # m from the route
    remaining: float = 0.0  # m of route left


class RouteFollower:

    def __init__(self, points, cfg: FollowConfig = None):
        if len(points) < 2:
            raise ValueError('a route needs at least 2 points')
        self.cfg = cfg or FollowConfig()
        self.base = [(p[0], p[1]) for p in points]
        n = len(self.base)
        self.normals = []   # left normal at each point, for detours (avoid.py)
        for i in range(n):
            a, b = self.base[max(i - 1, 0)], self.base[min(i + 1, n - 1)]
            dx, dy = b[0] - a[0], b[1] - a[1]
            L = math.hypot(dx, dy) or 1.0
            self.normals.append((-dy / L, dx / L))
        self.set_offsets(None)
        self.index = 0
        self.turning = False

    def set_offsets(self, offsets):
        """Shift the route sideways by offsets[i] m at point i (left = +), for a detour
        round an obstacle. None = the taught route. The point numbers stay the same."""
        if offsets is None:
            self.pts = list(self.base)
        else:
            self.pts = [(x + o * nx, y + o * ny)
                        for (x, y), (nx, ny), o in zip(self.base, self.normals, offsets)]
        self.s = [0.0]   # distance along the route at each point
        for a, b in zip(self.pts, self.pts[1:]):
            self.s.append(self.s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))

    def _nearest(self, x, y):
        best, best_d = self.index, float('inf')
        i = self.index
        while i < len(self.pts) and self.s[i] - self.s[self.index] <= self.cfg.search_ahead:
            d = math.hypot(self.pts[i][0] - x, self.pts[i][1] - y)
            if d < best_d:
                best, best_d = i, d
            i += 1
        return best, best_d

    def update(self, x, y, yaw):
        c = self.cfg
        self.index, xtrack = self._nearest(x, y)
        remaining = self.s[-1] - self.s[self.index]
        out = Command(index=self.index, xtrack=xtrack, remaining=remaining)
        if xtrack > c.off_route:
            out.state = 'off_route'
            return out
        if remaining <= c.goal_tolerance:
            out.state = 'done'
            return out

        j = self.index   # aim point: `lookahead` m further along (or the last point)
        while j < len(self.pts) - 1 and self.s[j] - self.s[self.index] < c.lookahead:
            j += 1
        dx, dy = self.pts[j][0] - x, self.pts[j][1] - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        dist = math.hypot(lx, ly)
        alpha = math.atan2(ly, lx)

        limit = c.rotate_done_deg if self.turning else c.rotate_in_place_deg
        self.turning = abs(alpha) > math.radians(limit) and dist > 0.05
        if self.turning:
            out.state = 'turn'
            out.w = math.copysign(c.rotate_speed, alpha)
            return out

        v = c.speed * max(0.4, math.cos(alpha))
        v = min(v, max(c.min_speed, c.speed * remaining / c.slow_radius))
        kappa = 2.0 * ly / max(dist * dist, 1e-3)   # pure pursuit curvature
        w = v * kappa
        if abs(w) > c.max_turn:                     # tight bend: keep the curve, go slower
            w = math.copysign(c.max_turn, w)
            v = max(c.min_speed, abs(w / kappa))
        out.v, out.w = v, w
        return out
