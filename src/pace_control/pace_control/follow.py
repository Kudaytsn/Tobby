"""Find the user behind the robot in a lidar scan and turn their distance
into a walking speed. No ROS here: used by pace_control_node AND by
tools/lidar_test.py --follow, so what you test is what runs.

Robot frame used everywhere in this file: x = forward, y = left, metres,
origin = lidar centre.

Idea (a leash, measured with the lidar):
  - The user holds a rigid handle, so they can only be in a small ZONE behind
    the robot. Everything outside it is ignored.
  - In the zone we look for LEGS: small clusters of points.
  - We LOCK onto the person found there, and afterwards only accept a person
    close to where they were last time (people don't jump).
  - The distance at lock-on is the user's natural distance (depends on handle
    length and arm). Lagging behind = distance grows -> slow down / stop.
    Catching up = distance shrinks -> allowed to go faster.
  - Lost -> stop. When unsure, stop.
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class FollowConfig:
    zone_min: float = 0.30        # m behind the lidar: closer = robot / handle pole
    zone_max: float = 1.40        # m behind the lidar
    zone_half_width: float = 0.50  # m to each side
    cluster_gap: float = 0.08     # m: points further apart start a new cluster (+2 % of range)
    leg_min_width: float = 0.03   # m: smaller = noise
    leg_max_width: float = 0.45   # m: wider = wall, bag... (two legs in trousers can merge)
    legs_max_apart: float = 0.60  # m: two clusters further apart are not one person
    gate: float = 0.35            # m: max jump between scans for the locked user
    lost_after: float = 0.6       # s without seeing the user -> lost
    smooth: float = 0.35          # 0..1, low-pass on the distance (higher = faster, noisier)
    min_natural: float = 0.40     # m: clamp for the distance learned at lock-on
    max_natural: float = 1.10
    # speed (m/s): v = pace - lag_gain * lag + push_gain * push
    deadband: float = 0.05        # m: small changes are ignored
    lag_gain: float = 1.5         # m/s per m the user falls behind
    push_gain: float = 1.0        # m/s per m the user comes closer
    stop_lag: float = 0.35        # m behind the natural distance -> stop and wait
    accel: float = 0.4            # m/s^2: speed-up limit (slowing down is immediate)


def scan_to_xy(angles_rad, ranges, min_range=0.10, max_range=12.0):
    """angles: robot frame, 0 = forward, counter-clockwise positive (ROS convention)."""
    a = np.asarray(angles_rad, dtype=np.float64)
    r = np.asarray(ranges, dtype=np.float64)
    ok = np.isfinite(r) & (r > min_range) & (r < max_range)
    a, r = a[ok], r[ok]
    order = np.argsort(a)              # clusters need points in angle order
    a, r = a[order], r[order]
    return np.stack([r * np.cos(a), r * np.sin(a)], axis=1)


def in_zone(xy, cfg: FollowConfig):
    x, y = xy[:, 0], xy[:, 1]
    z = xy[(x <= -cfg.zone_min) & (x >= -cfg.zone_max) & (np.abs(y) <= cfg.zone_half_width)]
    # sweep order as seen looking backwards (no +-180 deg jump in the middle of the zone)
    return z[np.argsort(np.arctan2(z[:, 1], -z[:, 0]))]


def clusters(xy, cfg: FollowConfig):
    """Split angle-ordered points into clusters; return (centre, width) of leg-sized ones."""
    if len(xy) == 0:
        return []
    groups, start = [], 0
    for i in range(1, len(xy)):
        r = math.hypot(*xy[i])
        if np.linalg.norm(xy[i] - xy[i - 1]) > cfg.cluster_gap + 0.02 * r:
            groups.append(xy[start:i])
            start = i
    groups.append(xy[start:])
    legs = []
    for g in groups:
        if len(g) < 2:
            continue
        width = float(np.linalg.norm(g[-1] - g[0]))
        if cfg.leg_min_width <= width <= cfg.leg_max_width:
            legs.append((g.mean(axis=0), width))
    return legs


def people(legs, cfg: FollowConfig):
    """Pair legs into person candidates (centre points). A lone leg also counts
    (the other one is often hidden behind it)."""
    cands, used = [], set()
    pairs = sorted(((np.linalg.norm(legs[i][0] - legs[j][0]), i, j)
                    for i in range(len(legs)) for j in range(i + 1, len(legs))))
    for d, i, j in pairs:
        if d <= cfg.legs_max_apart and i not in used and j not in used:
            cands.append((legs[i][0] + legs[j][0]) / 2)
            used |= {i, j}
    cands += [legs[i][0] for i in range(len(legs)) if i not in used]
    return cands


@dataclass
class UserTracker:
    cfg: FollowConfig = field(default_factory=FollowConfig)
    pos: np.ndarray = None        # last user position (x, y)
    distance: float = None        # smoothed distance behind (m, positive)
    natural: float = None         # distance learned at lock-on
    last_seen: float = None       # time (s)
    legs: list = field(default_factory=list)  # for drawing

    @property
    def locked(self):
        return self.pos is not None

    def reset(self):
        self.pos = self.distance = self.natural = self.last_seen = None

    def update(self, xy, now):
        """xy: all scan points (robot frame). Returns 'locked', 'found', 'tracking' or 'lost'/'searching'."""
        cfg = self.cfg
        self.legs = clusters(in_zone(xy, cfg), cfg)
        cands = people(self.legs, cfg)

        if self.locked:
            best = min(cands, key=lambda c: np.linalg.norm(c - self.pos), default=None)
            if best is not None and np.linalg.norm(best - self.pos) <= cfg.gate:
                self.pos, self.last_seen = best, now
                self.distance += cfg.smooth * (-best[0] - self.distance)
                return 'tracking'
            if now - self.last_seen > cfg.lost_after:
                self.reset()
                return 'lost'
            return 'tracking'          # short gap: keep the last value

        if not cands:
            return 'searching'
        best = min(cands, key=lambda c: np.hypot(c[1], c[0] + 0.7))   # nearest to "0.7 m straight behind"
        self.pos, self.last_seen = best, now
        self.distance = float(-best[0])
        self.natural = float(np.clip(self.distance, cfg.min_natural, cfg.max_natural))
        return 'found'

    @property
    def lag(self):
        """+ = user is further back than natural (lagging), - = closer (pushing)."""
        return None if self.distance is None else self.distance - self.natural


class PaceFollower:
    """Turns the user's lag into a speed limit, with a gentle speed-up ramp."""

    def __init__(self, cfg: FollowConfig = None):
        self.cfg = cfg or FollowConfig()
        self.speed = 0.0
        self.last_t = None

    def update(self, lag, pace, now):
        """lag: from UserTracker (None = no user). pace: chosen pace level (m/s).
        Returns (speed m/s, reason)."""
        cfg = self.cfg
        dt = 0.0 if self.last_t is None else min(now - self.last_t, 0.5)
        self.last_t = now
        if lag is None:
            target, reason = 0.0, 'no user'
        elif lag >= cfg.stop_lag:
            target, reason = 0.0, 'waiting for user'
        else:
            behind = max(0.0, lag - cfg.deadband)
            ahead = max(0.0, -lag - cfg.deadband)
            target = pace - cfg.lag_gain * behind + cfg.push_gain * ahead
            target = float(np.clip(target, 0.0, pace * 1.3))
            reason = 'user lagging' if behind else ('user pushing' if ahead else 'in step')
        if target > self.speed:
            self.speed = min(target, self.speed + cfg.accel * dt)
        else:
            self.speed = target
        return self.speed, reason
