#!/usr/bin/env python3
"""Find the robot's front in ROS /scan -> pace_control's lidar_yaw_offset_deg.

The raw LD19 front is 88 deg clockwise (tools/lidar_test.py), but the ROS
driver may convert angles. Run while the robot runs (ros.sh dog):
    bash ~/doggy_ws/tools/ros.sh python3 /home/ws/doggy_ws/tools/scan_check.py

1. Put a box ~0.5 m straight IN FRONT, nothing else that close -> note the offset it prints
2. Move it ~0.5 m to the robot's LEFT -> the angle should go UP by ~90 (ROS counts
   counter-clockwise). If it goes DOWN, the scan is mirrored: tell Claude.
Put the offset into src/guide_dog_bringup/config/pace_control.yaml (lidar_yaw_offset_deg).
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MIN_RANGE = 0.15   # ignore the robot itself


class ScanCheck(Node):

    def __init__(self):
        super().__init__('scan_check')
        self.last = 0.0
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        print('waiting for /scan ... (is the robot running? ros.sh dog)')

    def on_scan(self, scan):
        if time.time() - self.last < 1.0:
            return
        self.last = time.time()
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > max(scan.range_min, MIN_RANGE)) & (r < scan.range_max)
        if not ok.any():
            print('no valid points')
            return
        i = int(np.argmin(np.where(ok, r, np.inf)))
        deg = math.degrees(math.atan2(math.sin(a[i]), math.cos(a[i])))
        print(f'closest {r[i]:.2f} m at ROS angle {deg:+6.1f} deg  ->  if that is the box IN FRONT: '
              f'lidar_yaw_offset_deg: {-deg:.0f}    (frame {scan.header.frame_id}, {len(r)} beams)')


def main():
    rclpy.init()
    node = ScanCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
