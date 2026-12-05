#!/usr/bin/env python3
"""See what ROS sees, in the Mac browser (same pages as the standalone tools):

    http://192.168.50.5:8000   camera  (/image_raw)
    http://192.168.50.5:8001   lidar   (/scan, top = robot front) + /pace/status
                               grey box = robot (ignored), cyan box = path checked for
                               obstacles, red/orange lines = stop/slow, red circle = nearest

Run inside the container while the robot runs (ros.sh dog):
    bash ~/doggy_ws/tools/ros.sh python3 /home/ws/doggy_ws/tools/ros_webview.py

Light on purpose: camera at most 3 pictures/s, shrunk to 640 px wide.
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'pace_control'))
import lidar_test  # noqa: E402  (render() draws the top-down lidar picture)
from pace_control.obstacles import Corridor, Footprint, nearest_ahead  # noqa: E402
from pace_control.follow import scan_to_xy  # noqa: E402
from webview import MjpegServer  # noqa: E402

PACE_YAML = os.path.join(HERE, '..', 'src', 'guide_dog_bringup', 'config', 'pace_control.yaml')


def load_pace_config():
    """Same robot outline / corridor / distances pace_control uses (its yaml)."""
    import yaml
    try:
        p = yaml.safe_load(open(PACE_YAML))['pace_control']['ros__parameters']
    except (OSError, KeyError, TypeError):
        p = {}
    return (Footprint(**p.get('robot', {})), Corridor(**p.get('corridor', {})),
            float(p.get('lidar_yaw_offset_deg', 0.0)), float(p.get('stop_distance', 0.4)),
            float(p.get('slow_distance', 1.2)), float(p.get('min_range', 0.10)))


class WebView(Node):

    def __init__(self, args):
        super().__init__('web_view')
        self.args = args
        self.bridge = CvBridge()
        self.cam_web = MjpegServer(args.camera_port, 'ROS camera /image_raw')
        self.lidar_web = MjpegServer(args.lidar_port, 'ROS lidar /scan (top = robot front)')
        self.last_cam = self.last_scan = 0.0
        self.status = ''
        (self.fp, self.cor, yaw, self.stop_d, self.slow_d,
         self.min_range) = load_pace_config()
        if args.yaw_offset is None:
            args.yaw_offset = yaw
        print(f'robot outline {self.fp}, corridor {self.cor}, yaw offset {args.yaw_offset} deg')
        self.create_subscription(Image, '/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/pace/status', self.on_status, 10)
        print(f'camera: http://192.168.50.5:{args.camera_port}   '
              f'lidar: http://192.168.50.5:{args.lidar_port}')

    def on_status(self, msg):
        self.status = msg.data

    def on_image(self, msg):
        now = time.time()
        if now - self.last_cam < 1.0 / self.args.camera_fps:
            return
        self.last_cam = now
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        if w > 640:
            img = cv2.resize(img, (640, int(h * 640 / w)), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            self.cam_web.publish(jpg.tobytes())

    def on_scan(self, scan):
        now = time.time()
        if now - self.last_scan < 0.2:
            return
        self.last_scan = now
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment \
            + math.radians(self.args.yaw_offset)
        ok = np.isfinite(r) & (r > 0)
        # render() wants LD19-style points: clockwise degrees, 0 = front
        points = [((-math.degrees(ai)) % 360, ri, 0) for ai, ri in zip(a[ok], r[ok])]
        # what pace_control reacts to: nearest point in the corridor, from the front edge
        xy = scan_to_xy(a[ok], r[ok], self.min_range)
        d, pt = nearest_ahead(xy, self.fp, self.cor)
        action = ('STOP' if d <= self.stop_d else
                  f'SLOW {100 * (d - self.stop_d) / (self.slow_d - self.stop_d):.0f}%'
                  if d < self.slow_d else 'GO')
        img = lidar_test.render(points, self.args, d, None, action)
        self.draw_zones(img, pt)
        if self.status:
            cv2.putText(img, self.status[:80], (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 0, 255), 1)
        ok, jpg = cv2.imencode('.jpg', img)
        if ok:
            self.lidar_web.publish(jpg.tobytes())


    def draw_zones(self, img, pt):
        """Robot outline (ignored) in grey, corridor (checked) in cyan, nearest obstacle red."""
        h, w = img.shape[:2]
        c = w // 2
        scale = (w / 2 - 20) / self.args.range
        px = lambda x, y: (int(c - y * scale), int(c - x * scale))  # noqa: E731
        fp, cor = self.fp, self.cor
        cv2.rectangle(img, px(fp.front + fp.margin, fp.half_width + fp.margin),
                      px(-fp.back - fp.margin, -fp.half_width - fp.margin), (150, 150, 150), 1)
        cv2.rectangle(img, px(fp.front + cor.length, cor.half_width),
                      px(fp.front + fp.margin, -cor.half_width), (220, 200, 0), 1)
        for dist, col in ((self.stop_d, (0, 0, 220)), (self.slow_d, (0, 160, 230))):
            cv2.line(img, px(fp.front + dist, cor.half_width),
                     px(fp.front + dist, -cor.half_width), col, 2)
        if pt is not None:
            cv2.circle(img, px(*pt), 7, (0, 0, 255), 2)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--camera-port', type=int, default=8000)
    p.add_argument('--lidar-port', type=int, default=8001)
    p.add_argument('--camera-fps', type=float, default=3.0)
    p.add_argument('--yaw-offset', type=float, default=None,
                   help='override pace_control lidar_yaw_offset_deg (default: from its yaml)')
    p.add_argument('--range', type=float, default=4.0)
    args = p.parse_args()
    # fields lidar_test.render() reads
    # (old wide cone hidden: the corridor drawn by draw_zones is what counts now)
    args.front, args.half_angle, args.stop, args.slow, args.min_range = 0.0, 0.0, 0.0, 0.0, 0.10
    rclpy.init()
    node = WebView(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
