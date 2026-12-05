#!/usr/bin/env python3
"""Picture of a learned course: the map with the route drawn on it (Mac, no ROS).

    .venv/bin/python tools/route_plot.py routes/demo        # writes routes/demo/route.png

Green dot = START mark, red dot = end, blue line = route. Walls should be thin,
straight, single lines; a doubled or bent wall means the odometry drifted while teaching.
"""
import os
import sys

import cv2
import yaml


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else 'routes/demo'
    with open(os.path.join(folder, 'map.yaml')) as f:
        meta = yaml.safe_load(f)
    img = cv2.imread(os.path.join(folder, meta['image']), cv2.IMREAD_GRAYSCALE)
    if img is None:
        sys.exit(f"cannot read {meta['image']} in {folder}")
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    scale = max(1, 1200 // max(img.shape))
    out = cv2.cvtColor(cv2.resize(img, None, fx=scale, fy=scale,
                                  interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    h = img.shape[0]
    px = lambda x, y: (int((x - ox) / res * scale), int((h - (y - oy) / res) * scale))  # noqa: E731

    path = os.path.join(folder, 'path.yaml')
    if os.path.exists(path):
        with open(path) as f:
            pts = [px(p[0], p[1]) for p in yaml.safe_load(f)['points']]
        for a, b in zip(pts, pts[1:]):
            cv2.line(out, a, b, (255, 80, 0), 2)
        cv2.circle(out, pts[0], 7, (0, 180, 0), -1)
        cv2.circle(out, pts[-1], 7, (0, 0, 255), -1)
        print(f'{len(pts)} route points')
    else:
        print('no path.yaml: map only')
    target = os.path.join(folder, 'route.png')
    cv2.imwrite(target, out)
    print(f'map {img.shape[1]}x{img.shape[0]} px, {res} m/px -> {target}')


if __name__ == '__main__':
    main()
