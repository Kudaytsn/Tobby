"""Obstacles on the route while following it. No ROS here (used by route_node and
tools/route_sim.py, so it can be tested on a PC with a simulated lidar).

Only what is ON THE ROUTE AHEAD counts: a band `band` m each side of the line
the robot is about to drive, up to `look_ahead` m past its front edge. People
and things beside the route are ignored, so it does not chatter.

What it is (2D lidar, so judged by shape and motion):
  person   walks (moves moving_dist m within moving_time s, measured in the smooth
           odom frame so position corrections do not count), or keeps looking like
           a pair of legs (2 leg-sized blobs) in most scans for ~1 s
           -> "Someone walking by." and wait. Gone -> drive on.
              Still standing in the way after person_wait s -> go round.
  object   anything else (box, backpack), reacted to at react_dist m (the same for all)
           -> "Be careful, obstacle ahead." and go round without stopping.

Going round = a DETOUR: the route is shifted sideways for a stretch
(ramp out, stay out past the obstacle, ramp back), on the side where the lidar
and the saved map show room. After it, the robot is back on the taught route.
The taught route itself is never changed. No room on either side -> stand
still and wait (the pace_control 0.4 m hard stop stays underneath as a safety net).

All positions here are in the MAP frame, metres. s = distance along the route,
d = sideways from it (left = +).
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class AvoidConfig:
    enabled: bool = True
    look_ahead: float = 1.6      # m past the front edge that is watched
    band: float = 0.30           # m each side of the line ahead that counts as "in the way"
    front: float = 0.15          # m lidar centre -> front bumper
    half_width: float = 0.13     # m, half the robot's width
    clearance: float = 0.25      # m between the robot's side and the obstacle while passing
    side_clear: float = 0.10     # m of extra free space needed beside the detour line
    wall_clear: float = 0.30     # m between the robot side and a wall of the saved map on a detour
    max_offset: float = 0.90     # m: widest sideways shift it will make
    ramp: float = 0.8            # m of route to swing out (and the same to swing back)
    before: float = 0.20         # m before the obstacle where it is fully out
    after: float = 0.45          # m past the obstacle it stays out (robot + user behind it)
    min_depth: float = 0.35      # m: the lidar only sees the front, assume at least this deep
    react_dist: float = 1.3      # m from the front edge: an object closer than this -> go round
                                 # (further away it is only watched: same reaction for every obstacle)
    confirm_time: float = 0.8    # s an object must be seen before going round it
    map_ignore: float = 0.20     # m: lidar points this close to a wall of the saved map are walls
    route_free: float = 0.25     # m each side of the taught route: map dots there are noise
    stop_dist: float = 0.60      # m from the front edge: stand still if not going round
    person_stop: float = 0.90    # m from the front edge: stand still for a person
    slow: float = 0.5            # x speed while something is ahead and not decided yet
    detour_speed: float = 0.8    # x speed during a detour
    moving_dist: float = 0.20    # m it must move within moving_time (odom frame) = someone walking
    moving_time: float = 0.4     # s
    slow_moving_dist: float = 0.25   # m moved in total over >= 0.6 s (up to 1.2 s) = someone walking slowly
    still_dist: float = 0.12     # m: an OBJECT must stay within this (else: keep watching, it may be a person)
    person_wait: float = 3.0     # s a person may stand still in the way before going round
    clear_time: float = 1.0      # s the way must stay clear before driving on after waiting
    say_again: float = 6.0       # s before the same sentence may be said again
    stop_repeat: float = 8.0     # s: while it stands still for something, say why again this often
    cluster_gap: float = 0.12    # m between lidar points that starts a new blob
    leg_min_width: float = 0.03  # m: a leg blob is between these widths
    leg_max_width: float = 0.20  # m: wider blob = not a leg (box side, backpack)
    legs_apart: float = 0.55     # m: two leg blobs closer than this = one person
    max_range: float = 3.5       # m: lidar points further away are ignored


SAY_OBSTACLE = 'Be careful, obstacle ahead.'
SAY_PERSON = 'Someone walking by.'
SAY_AROUND = 'Going around.'
PHRASES = [SAY_OBSTACLE, SAY_PERSON, SAY_AROUND]


def smoothstep(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


class RouteGeom:
    """The taught route as a polyline: distance along it and sideways from it."""

    def __init__(self, points):
        self.p = np.array([(q[0], q[1]) for q in points], dtype=float)
        seg = np.diff(self.p, axis=0)
        self.len = np.hypot(seg[:, 0], seg[:, 1])
        self.len[self.len < 1e-6] = 1e-6
        self.u = seg / self.len[:, None]                       # unit direction per segment
        self.s = np.concatenate(([0.0], np.cumsum(self.len)))
        t = np.zeros_like(self.p)                              # tangent per point
        t[:-1] += self.u
        t[1:] += self.u
        t /= np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
        self.n = np.column_stack((-t[:, 1], t[:, 0]))          # left normal per point

    def project(self, xy, s_lo, s_hi):
        """(s, d) of each point against the route between s_lo and s_hi
        (nan where the point is not next to that part of the route)."""
        out_s = np.full(len(xy), np.nan)
        out_d = np.full(len(xy), np.nan)
        segs = np.nonzero((self.s[1:] >= s_lo) & (self.s[:-1] <= s_hi))[0]
        if len(xy) == 0 or len(segs) == 0:
            return out_s, out_d
        a = self.p[segs]                                       # K x 2
        u = self.u[segs]
        rel = xy[:, None, :] - a[None, :, :]                   # M x K x 2
        t = np.clip(np.einsum('mkj,kj->mk', rel, u), 0.0, self.len[segs][None, :])
        foot = a[None] + t[..., None] * u[None]
        dist = np.hypot(xy[:, None, 0] - foot[..., 0], xy[:, None, 1] - foot[..., 1])
        k = np.argmin(dist, axis=1)
        m = np.arange(len(xy))
        cross = u[k, 0] * rel[m, k, 1] - u[k, 1] * rel[m, k, 0]
        s = self.s[segs][k] + t[m, k]
        ok = (s >= s_lo) & (s <= s_hi)
        out_s[ok] = s[ok]
        out_d[ok] = (np.sign(cross) * dist[m, k])[ok]
        return out_s, out_d

    def point_at(self, s):
        i = int(np.clip(np.searchsorted(self.s, s) - 1, 0, len(self.u) - 1))
        return self.p[i] + self.u[i] * (s - self.s[i])


@dataclass
class Detour:
    s0: float          # starts swinging out
    s1: float          # fully out
    s2: float          # starts swinging back
    s3: float          # back on the route
    off: float         # m sideways (left = +)
    pts: np.ndarray    # the obstacle points it goes round (map frame)

    def offset(self, s):
        s = np.asarray(s, dtype=float)
        up = smoothstep((s - self.s0) / max(self.s1 - self.s0, 1e-6))
        down = 1.0 - smoothstep((s - self.s2) / max(self.s3 - self.s2, 1e-6))
        return self.off * np.minimum(up, down)


class MapGrid:
    """The saved map (map.yaml + map.pgm) as a yes/no 'wall here' grid."""

    def __init__(self, occupied, resolution, origin_xy):
        self.occ = occupied                # rows from the TOP of the image
        self.res = resolution
        self.ox, self.oy = origin_xy

    @classmethod
    def load(cls, yaml_path):
        import os
        import yaml
        with open(yaml_path) as f:
            info = yaml.safe_load(f)
        img = os.path.join(os.path.dirname(yaml_path), info['image'])
        with open(img, 'rb') as f:
            data = f.read()
        fields, pos = [], 0
        while len(fields) < 4:                           # P5 header: magic, w, h, max
            while data[pos:pos + 1].isspace():
                pos += 1
            if data[pos:pos + 1] == b'#':
                pos = data.index(b'\n', pos)
                continue
            start = pos
            while not data[pos:pos + 1].isspace():
                pos += 1
            fields.append(data[start:pos])
        w, h = int(fields[1]), int(fields[2])
        pix = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos + 1).reshape(h, w)
        occ_thresh = float(info.get('occupied_thresh', 0.65))
        p = (255 - pix) / 255.0 if not info.get('negate', 0) else pix / 255.0
        return cls(p > occ_thresh, float(info['resolution']), info['origin'][:2])

    def _grown(self, radius):
        """Walls grown by `radius` m (made once per radius)."""
        if not hasattr(self, '_cache'):
            self._cache = {}
        r = int(math.ceil(radius / self.res))
        if r not in self._cache:
            h, w = self.occ.shape
            pad = np.pad(self.occ, r)
            g = np.zeros_like(self.occ)
            for dr in range(-r, r + 1):
                for dc in range(-r, r + 1):
                    if dr * dr + dc * dc <= r * r:
                        g |= pad[r + dr:r + dr + h, r + dc:r + dc + w]
            self._cache[r] = g
        return self._cache[r]

    def occupied_near(self, xy, radius):
        """True for each point that has a wall within `radius` m."""
        g = self._grown(radius)
        h, w = g.shape
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        c = ((xy[:, 0] - self.ox) / self.res).astype(int)
        r = h - 1 - ((xy[:, 1] - self.oy) / self.res).astype(int)
        inside = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        out = np.zeros(len(xy), dtype=bool)
        out[inside] = g[r[inside], c[inside]]
        return out


@dataclass
class Decision:
    factor: float = 1.0          # x speed
    stop: bool = False           # stand still
    say: str = None              # sentence to speak now
    offsets: object = None       # new sideways shift per route point (array), or None = unchanged
    status: str = ''


class Avoider:

    def __init__(self, points, cfg: AvoidConfig = None, grid: MapGrid = None):
        self.cfg = cfg or AvoidConfig()
        self.geom = RouteGeom(points)
        self.grid = self._clean(grid) if grid is not None else None
        self.detour = None
        self.state = 'clear'
        self.track = []              # [(t, centroid)] of the nearest thing in the way
        self.first_seen = None
        self.is_person = False
        self.shapes = []             # [(t, looked like a pair of legs)]
        self.moves = []              # times it looked like it moved
        self.last_moving = None
        self.clear_since = None
        self.person_since = None
        self.said = {}               # sentence -> time
        self.stopped = False         # standing still for something (last update)
        self.stop_said = -1e9        # when the reason for standing still was last said
        self.last_said = -1e9        # when anything was last said

    # ---------- helpers ----------
    def _clean(self, grid):
        """The robot drove along the route while teaching, so it is free space. Stray
        map dots there (noise, the teacher's legs) would hide a box standing on them
        (points near map walls are ignored), so drop them here. The map file is not changed."""
        occ = grid.occ.copy()
        h, w = occ.shape
        r = int(math.ceil(self.cfg.route_free / grid.res))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        disk = yy * yy + xx * xx <= r * r
        for s in np.arange(0.0, self.geom.s[-1] + 0.01, grid.res):
            x, y = self.geom.point_at(s)
            c, row = int((x - grid.ox) / grid.res), h - 1 - int((y - grid.oy) / grid.res)
            r0, c0 = row - r, c - r
            sub = occ[max(r0, 0):row + r + 1, max(c0, 0):c + r + 1]
            d = disk[max(-r0, 0):max(-r0, 0) + sub.shape[0], max(-c0, 0):max(-c0, 0) + sub.shape[1]]
            sub[d] = False
        return MapGrid(occ, grid.res, (grid.ox, grid.oy))

    def _clusters(self, xy):
        if len(xy) == 0:
            return []
        step = np.hypot(*np.diff(xy, axis=0).T)
        cuts = np.nonzero(step > self.cfg.cluster_gap)[0] + 1
        return [c for c in np.split(np.arange(len(xy)), cuts) if len(c) >= 2]

    def _leg(self, width):
        return self.cfg.leg_min_width <= width <= self.cfg.leg_max_width

    def _say(self, text, now, out):
        if now - self.said.get(text, -1e9) >= self.cfg.say_again and out.say is None:
            self.said[text] = now
            out.say = text

    def _offsets(self):
        if self.detour is None:
            return np.zeros(len(self.geom.p))
        return self.detour.offset(self.geom.s)

    def _current_offset(self, s):
        return self.detour.offset(s) if self.detour is not None else np.zeros_like(s)

    def _grow(self, xy, s_robot):
        """While going round: more of the same obstacle comes into view (its side,
        its back). Widen / lengthen the detour on the SAME side, keeping the part
        already driven, so it is not mistaken for a new obstacle. Returns the
        points that belong to it (they are not 'in the way')."""
        det, c = self.detour, self.cfg
        if len(xy) == 0 or len(det.pts) == 0:
            return np.zeros(len(xy), dtype=bool)
        near = np.zeros(len(xy), dtype=bool)
        for chunk in range(0, len(det.pts), 200):
            p = det.pts[chunk:chunk + 200]
            dd = np.hypot(xy[:, None, 0] - p[None, :, 0], xy[:, None, 1] - p[None, :, 1])
            near |= dd.min(axis=1) < 0.25
        if not near.any():
            return near
        pts = np.vstack((det.pts, xy[near]))[-600:]
        s, d = self.geom.project(pts, s_robot - 1.5, s_robot + c.front + c.look_ahead + 3.0)
        ok = ~np.isnan(s)
        if ok.any():
            side = 1 if det.off > 0 else -1
            need = (d[ok].max() + c.half_width + c.clearance) if side > 0 \
                else (d[ok].min() - c.half_width - c.clearance)
            off = need if side * need > side * det.off else det.off
            s2 = max(det.s2, float(s[ok].max()) + c.after)
            if abs(off) <= c.max_offset and (abs(off - det.off) > 0.02 or s2 > det.s2 + 0.02):
                det.off, det.s2 = float(off), s2
                det.s3 = min(s2 + c.ramp, float(self.geom.s[-1]))
                self._grown_now = True
        det.pts = pts
        return near

    def _plan(self, obst_xy, others_xy, s_robot, prefer=0):
        """Detour round obst_xy, or None if there is no room on either side."""
        c = self.cfg
        lo, hi = s_robot - 0.5, s_robot + c.front + c.look_ahead + 3.0
        s, d = self.geom.project(obst_xy, lo, hi)
        ok = ~np.isnan(s)
        if not ok.any():
            return None
        s, d = s[ok], d[ok]
        s_min, s_max = float(s.min()), float(max(s.max(), s.min() + c.min_depth))
        s1 = s_min - c.before
        s0 = max(s1 - c.ramp, s_robot + 0.05)
        s2 = s_max + c.after
        s3 = min(s2 + c.ramp, float(self.geom.s[-1]))
        so, do = self.geom.project(others_xy, s0 - 0.3, s3 + 0.3)
        keep = ~np.isnan(so)
        so, do = so[keep], do[keep]
        options = []
        for side in (-1, 1):
            off = (d.min() - c.half_width - c.clearance) if side < 0 \
                else (d.max() + c.half_width + c.clearance)
            if side * off <= 0 or abs(off) > c.max_offset:
                continue
            det = Detour(s0, s1, s2, s3, float(off), obst_xy)
            if len(so) and (np.abs(do - det.offset(so)) < c.half_width + c.side_clear).any():
                continue                                   # something else in the way there
            if self.grid is not None:
                ss = np.arange(s0, s3, 0.05)
                idx = np.clip(np.searchsorted(self.geom.s, ss) - 1, 0, len(self.geom.u) - 1)
                base = self.geom.p[idx] + self.geom.u[idx] * (ss - self.geom.s[idx])[:, None]
                path = base + det.offset(ss)[:, None] * self.geom.n[idx]
                if self.grid.occupied_near(path, c.half_width + c.wall_clear).any():
                    continue                               # a wall from the saved map
            options.append((side != prefer if prefer else 0, abs(off), det))
        if not options:
            return None
        return min(options, key=lambda o: (o[0], o[1]))[2]

    # ---------- main ----------
    def update(self, xy, s_robot, now, xy_odom=None):
        """See _update. On top: it NEVER stands still without saying why. Each time
        it stops (and every stop_repeat s while it stays stopped) it says the reason."""
        out = self._update(xy, s_robot, now, xy_odom)
        if out.say:
            self.last_said = now
        deciding = out.status.startswith('something')      # not yet known: person or object?
        if out.stop and deciding:
            # standing still for at most confirm_time while it finds out what it is: say
            # NOTHING yet (it would say "obstacle" for someone walking by), the right
            # sentence comes once it knows. Counts as not stopped yet for the rule below.
            return out
        if out.stop:
            why = SAY_PERSON if self.state == 'person' else SAY_OBSTACLE
            if out.say:
                self.stop_said = now
            elif not self.stopped:                          # it just stopped
                if now - self.said.get(why, -1e9) > self.cfg.stop_repeat:   # (not said just now)
                    out.say = why
                    self.said[why] = self.last_said = self.stop_said = now
                else:
                    self.stop_said = now
            elif now - max(self.stop_said, self.said.get(why, -1e9)) >= self.cfg.stop_repeat:
                # still standing: say it again
                out.say = why
                self.said[why] = self.last_said = self.stop_said = now
        self.stopped = out.stop
        return out

    def _update(self, xy, s_robot, now, xy_odom=None):
        """xy: lidar points in the map frame IN SCAN ORDER (for blob finding),
        s_robot: where the robot is along the route, now: time in s,
        xy_odom: the same points in the odom frame (smooth, no AMCL corrections):
        used to tell if something MOVES. Without it the map frame is used."""
        c, out = self.cfg, Decision()
        if not c.enabled:
            return out
        if self.detour is not None and s_robot > self.detour.s3:
            self.detour = None                                # back on the route
            out.offsets = self._offsets()
            self.state = 'clear'

        # --- what is in the way (only things that are NOT walls of the saved map) ---
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        xo = xy if xy_odom is None else np.asarray(xy_odom, dtype=float).reshape(-1, 2)
        if self.grid is not None and len(xy):
            keep = ~self.grid.occupied_near(xy, c.map_ignore)
            xy, xo = xy[keep], xo[keep]
        if self.detour is not None:
            self._grown_now = False
            keep = ~self._grow(xy, s_robot)                   # the obstacle we are going round
            xy, xo = xy[keep], xo[keep]
            if self._grown_now:
                out.offsets = self._offsets()
        s_lo, s_hi = s_robot + 0.05, s_robot + c.front + c.look_ahead
        s, d = self.geom.project(xy, s_robot - 0.3, s_hi + 0.5)
        e = d - self._current_offset(np.nan_to_num(s))
        blocking = ~np.isnan(s) & (s >= s_lo) & (s <= s_hi) & (np.abs(e) < c.band)
        clusters = self._clusters(xy)
        groups = []
        if blocking.any():
            info = [(cl, xy[cl].mean(axis=0), float(np.hypot(*(xy[cl[-1]] - xy[cl[0]]))),
                     bool(blocking[cl].any())) for cl in clusters]
            used = set()
            for i, (cl, cen, wid, blk) in enumerate(info):
                if not blk or i in used:
                    continue
                members = [i]
                used.add(i)
                for j, (cl2, cen2, wid2, blk2) in enumerate(info):
                    if j in used:
                        continue
                    near = np.hypot(*(cen2 - cen)) < c.legs_apart
                    legs = self._leg(wid) and self._leg(wid2)
                    if near and (legs or blk2):
                        members.append(j)
                        used.add(j)
                idx = np.concatenate([info[k][0] for k in members])
                bs = s[idx][blocking[idx]]
                legs = [k for k in members if self._leg(info[k][2])]
                # a pair of legs: exactly 2 leg-sized blobs, a hand's width or more apart
                pair = (len(members) == 2 and len(legs) == 2 and
                        0.08 <= np.hypot(*(info[legs[0]][1] - info[legs[1]][1])) <= c.legs_apart)
                groups.append({
                    'idx': idx,
                    'centroid': xo[idx].mean(axis=0),
                    'dist': float(bs.min() - s_robot - c.front) if len(bs) else math.inf,
                    'person_shape': pair,
                })
        groups = [g for g in groups if g['dist'] < math.inf]
        g = min(groups, key=lambda q: q['dist']) if groups else None

        # --- nothing in the way ---
        if g is None:
            if not self.track or now - self.track[-1][0] > 1.0:   # gone for 1 s: forget it
                self.track, self.first_seen, self.shapes, self.moves = [], None, [], []
            if self.state in ('person', 'blocked'):
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since < c.clear_time:
                    out.stop = True
                    out.status = f'{self.state}: way clear, waiting {c.clear_time:.0f} s'
                    return out
            self.clear_since = None
            self.state = 'detour' if self.detour is not None else 'clear'
            out.factor = c.detour_speed if self.detour is not None else 1.0
            out.status = self.state
            return out
        self.clear_since = None

        # --- track it (odom frame): is it moving? does it keep looking like legs? ---
        if self.track and np.hypot(*(g['centroid'] - self.track[-1][1])) > 0.6:
            self.track, self.first_seen, self.shapes, self.moves = [], None, [], []   # a different thing
        if self.first_seen is None:
            self.first_seen = now
            self.is_person = False
        self.track.append((now, g['centroid']))
        self.track = [(t, p) for t, p in self.track if now - t <= 1.2]
        self.shapes = [(t, v) for t, v in self.shapes if now - t <= 1.2] + [(now, g['person_shape'])]
        t0, p0 = self.track[0]
        if now - t0 >= c.moving_time and np.hypot(*(g['centroid'] - p0)) >= c.moving_dist:
            self.moves = [t for t in self.moves if now - t <= 1.0] + [now]
            if len(self.moves) >= 2:                  # moved in 2+ scans in a row, not one jump
                self.last_moving = now
                self.is_person = True                 # it walked: a person (stays so while tracked)
        span, net = now - t0, float(np.hypot(*(g['centroid'] - p0)))
        if span >= 0.6 and net >= c.slow_moving_dist:  # slow but steady: someone walking slowly
            self.last_moving = now
            self.is_person = True
        moving = self.last_moving is not None and now - self.last_moving < 1.0
        votes = [v for _, v in self.shapes]
        legs = len(votes) >= 5 and sum(votes) >= 0.7 * len(votes)   # legs in most recent scans
        person = self.is_person or legs
        dist = g['dist']
        others = np.delete(xy, g['idx'], axis=0)

        # --- a person: wait for them, go round only if they stay ---
        if person and self.state != 'person' and dist > c.look_ahead:
            out.status = f'person {dist:.2f} m ahead, not near yet'
            return out
        if person:
            if self.state != 'person':
                self.state, self.person_since = 'person', now
                self._say(SAY_PERSON, now, out)
            still = now - max(self.person_since, self.last_moving or -1e9)
            if still >= c.person_wait:
                det = self._plan(xy[g['idx']], others, s_robot)
                if det is not None:
                    self.detour, self.state = det, 'detour'
                    out.offsets = self._offsets()
                    self._say(SAY_AROUND, now, out)
                    out.factor = c.detour_speed
                    out.status = f'going round a person, {"left" if det.off > 0 else "right"} {abs(det.off):.2f} m'
                    return out
            out.stop = dist <= c.person_stop
            out.factor = c.slow
            out.status = f'person {dist:.2f} m ahead ({"moving" if moving else f"still {still:.1f} s"})'
            return out

        # --- an object: go round it, always starting at the same distance ---
        if dist > c.react_dist:                       # seen, but far: keep walking normally
            out.factor = c.detour_speed if self.detour is not None else 1.0
            out.status = f'something {dist:.2f} m ahead, watching'
            return out
        if now - self.first_seen < c.confirm_time:
            out.factor = c.slow
            out.stop = dist <= c.stop_dist
            out.status = f'something {dist:.2f} m ahead, checking'
            return out
        if self.detour is None and net > c.still_dist:  # not still: maybe someone, keep watching
            out.factor = c.slow
            out.stop = dist <= c.stop_dist
            out.status = f'something {dist:.2f} m ahead, checking (it moves {net:.2f} m)'
            return out
        if self.state != 'blocked':
            self._say(SAY_OBSTACLE, now, out)
        pts = xy[g['idx']] if self.detour is None else np.vstack((self.detour.pts, xy[g['idx']]))
        prefer = 0 if self.detour is None else (1 if self.detour.off > 0 else -1)
        det = self._plan(pts, others, s_robot, prefer)
        if det is not None:
            self.detour, self.state = det, 'detour'
            out.offsets = self._offsets()
            out.factor = c.detour_speed
            out.status = f'going round, {"left" if det.off > 0 else "right"} {abs(det.off):.2f} m'
            return out
        self.state = 'blocked'
        out.stop = dist <= c.stop_dist
        out.factor = c.slow
        out.status = f'obstacle {dist:.2f} m ahead, no room to go round: waiting'
        return out
