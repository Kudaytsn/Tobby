#!/usr/bin/env python3
"""Odometry check for calibration (docs/ROUTE.md, "Calibration"). Run while the
robot runs (ros.sh teleop or ros.sh dog), in a 2nd tab:
    bash ~/doggy_ws/tools/ros.sh odom

Prints once a second what the robot THINKS it did since this tool started:
    forward   m driven (wheel encoders)
    turned    degrees, counted through full turns (left = +)
    speed     current m/s and deg/s
Compare with a tape measure / a full turn on the floor. Ctrl-C = start again from 0.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


class OdomCheck(Node):

    def __init__(self):
        super().__init__('odom_check')
        self.prev = None
        self.dist = 0.0
        self.turn = 0.0
        self.last = None
        self.volts = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Float32, '/voltage', self.on_volts, 10)
        self.create_timer(1.0, self.show)
        print('waiting for /odom ... (is the robot running?)')

    def on_volts(self, msg):
        self.volts = msg.data

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.prev is not None:
            px, py, pyaw = self.prev
            step = math.hypot(p.x - px, p.y - py)
            heading = math.atan2(p.y - py, p.x - px)
            back = step > 1e-6 and abs(math.atan2(math.sin(heading - yaw),
                                                  math.cos(heading - yaw))) > math.pi / 2
            self.dist += -step if back else step
            self.turn += math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
        self.prev = (p.x, p.y, yaw)
        self.last = msg

    def show(self):
        if self.last is None:
            return
        t = self.last.twist.twist
        volts = f' | battery {self.volts:.1f} V' if self.volts is not None else ''
        print(f'forward {self.dist:+7.3f} m | turned {math.degrees(self.turn):+8.1f} deg | '
              f'speed {t.linear.x:+.2f} m/s {math.degrees(t.angular.z):+6.1f} deg/s{volts}')


def main():
    rclpy.init()
    node = OdomCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
