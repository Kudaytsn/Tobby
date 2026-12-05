"""What counts as an obstacle: only things IN THE ROBOT'S PATH. No ROS here
(used by pace_control_node and tools/ros_webview.py, so the picture shows
exactly what the robot reacts to).

Robot frame: x = forward, y = left, metres, origin = lidar centre.

    ignored: the robot's own footprint (+ a small margin): mount posts, cables, handle
    checked: a CORRIDOR straight ahead, as wide as the robot + margin,
             from the front edge out to `length`
    everything else (sides, behind) is not an obstacle

Distances returned are from the robot's FRONT EDGE, not the lidar centre.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class Footprint:
    front: float = 0.12        # m, lidar centre -> front bumper   (TODO measure)
    back: float = 0.15         # m, lidar centre -> rear edge      (TODO measure)
    half_width: float = 0.12   # m, half the robot's width         (TODO measure)
    margin: float = 0.04       # m around the footprint that still counts as robot


@dataclass
class Corridor:
    half_width: float = 0.25   # m: robot half width + room to pass
    length: float = 2.0        # m ahead of the front edge that is checked


def drop_robot(xy, fp: Footprint):
    """Remove points that are on the robot itself."""
    x, y = xy[:, 0], xy[:, 1]
    on_robot = (x <= fp.front + fp.margin) & (x >= -fp.back - fp.margin) \
        & (np.abs(y) <= fp.half_width + fp.margin)
    return xy[~on_robot]


def in_corridor(xy, fp: Footprint, cor: Corridor):
    x, y = xy[:, 0], xy[:, 1]
    return xy[(x > fp.front + fp.margin) & (x <= fp.front + cor.length)
              & (np.abs(y) <= cor.half_width)]


def nearest_ahead(xy, fp: Footprint, cor: Corridor):
    """(distance from the front edge, point) of the nearest obstacle in the path,
    or (inf, None)."""
    pts = in_corridor(drop_robot(xy, fp), fp, cor)
    if len(pts) == 0:
        return float('inf'), None
    i = int(np.argmin(pts[:, 0]))
    return float(pts[i, 0] - fp.front), pts[i]


def rotate(xy, theta):
    """Points as seen by the robot after turning theta rad (left = +)."""
    c, s = np.cos(theta), np.sin(theta)
    return np.column_stack((xy[:, 0] * c + xy[:, 1] * s, -xy[:, 0] * s + xy[:, 1] * c))


def heading_free(pts, fp: Footprint, cor: Corridor, theta):
    """Free distance (from the front edge) along the corridor turned by theta."""
    p = in_corridor(rotate(pts, theta), fp, cor)
    return float(p[:, 0].min() - fp.front) if len(p) else float('inf')


def best_heading(xy, fp: Footprint, cor: Corridor, need, max_deg=90, step_deg=15, prefer=0):
    """Smallest turn (rad, left = +) whose corridor is free for at least `need` m.
    `prefer` = side we are already dodging to (+1 left, -1 right, 0 none): tried
    first, so noise can't make it flip left/right. (None, free straight) if no
    direction up to max_deg is free."""
    pts = drop_robot(xy, fp)
    straight = heading_free(pts, fp, cor, 0.0)
    if straight >= need:
        return 0.0, straight
    for mag in range(step_deg, max_deg + 1, step_deg):
        free = {s: heading_free(pts, fp, cor, np.radians(s * mag)) for s in (1, -1)}
        order = [prefer, -prefer] if prefer else sorted(free, key=free.get, reverse=True)
        for s in order:
            if free[s] >= need:
                return float(np.radians(s * mag)), free[s]
    return None, straight
