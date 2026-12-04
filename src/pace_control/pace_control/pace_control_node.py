"""pace_control: walking speed from the handle + lidar -> Nav2 /speed_limit.

Subscribes:
  /scan          (sensor_msgs/LaserScan)              LD19 lidar
  /handle/state  (guide_dog_interfaces/HandleState)   handle_driver
Publishes:
  /speed_limit   (nav2_msgs/SpeedLimit)  absolute m/s, read by Nav2 controller_server
  /speech        (std_msgs/String)       "Pace: slow" etc.
  /speech/urgent (std_msgs/String)       "Obstacle ahead" (interrupts other speech)

Speed = chosen pace level
        x 0 if the user lets go of the handle or pressed stop
        x ramp down to 0 between slow_distance and stop_distance of an obstacle ahead

NOTE: in Nav2, speed_limit == 0.0 means "NO limit". So "stopped" is sent as
`stopped_speed` (a tiny positive value). This is NOT a safety stop: for that,
also run the Nav2 collision_monitor, which can really stop the base.
"""
import math

import numpy as np
import rclpy
from guide_dog_interfaces.msg import HandleState
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class PaceControl(Node):

    def __init__(self):
        super().__init__('pace_control')
        self.declare_parameter('pace_levels', [0.3, 0.5, 0.7])  # m/s: slow, normal, fast
        self.declare_parameter('pace_names', ['slow', 'normal', 'fast'])
        self.declare_parameter('start_level', 1)
        self.declare_parameter('front_half_angle_deg', 30.0)  # cone checked in front
        self.declare_parameter('lidar_yaw_offset_deg', 0.0)   # if LD19 is not mounted facing forward
        self.declare_parameter('stop_distance', 0.5)          # m
        self.declare_parameter('slow_distance', 1.5)          # m
        self.declare_parameter('min_grip_force', 2.0)         # N
        self.declare_parameter('handle_timeout', 0.5)         # s without handle msg -> stop
        self.declare_parameter('warn_cooldown', 4.0)          # s between obstacle warnings
        self.declare_parameter('stopped_speed', 0.01)         # m/s, see NOTE above
        self.declare_parameter('rate', 10.0)                  # Hz

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.levels = list(gp('pace_levels'))
        self.level_names = list(gp('pace_names'))
        self.level = int(gp('start_level'))
        self.half_angle = math.radians(gp('front_half_angle_deg'))
        self.yaw_offset = math.radians(gp('lidar_yaw_offset_deg'))
        self.stop_dist = gp('stop_distance')
        self.slow_dist = gp('slow_distance')
        self.min_grip = gp('min_grip_force')
        self.handle_timeout = gp('handle_timeout')
        self.warn_cooldown = gp('warn_cooldown')
        self.stopped_speed = gp('stopped_speed')

        self.front_distance = math.inf
        self.paused = False
        self.grip_ok = False
        self.last_handle = None   # last HandleState (for button edge detection)
        self.last_handle_time = None
        self.last_warn_time = None

        self.limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.speech_pub = self.create_publisher(String, '/speech', 10)
        self.urgent_pub = self.create_publisher(String, '/speech/urgent', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(HandleState, '/handle/state', self.on_handle, 10)
        self.create_timer(1.0 / gp('rate'), self.update)

    # ---------- inputs ----------
    def on_scan(self, scan: LaserScan):
        r = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(r)) * scan.angle_increment + self.yaw_offset
        angles = np.arctan2(np.sin(angles), np.cos(angles))  # wrap to [-pi, pi]
        valid = (np.abs(angles) <= self.half_angle) & np.isfinite(r) \
            & (r > scan.range_min) & (r < scan.range_max)
        self.front_distance = float(r[valid].min()) if valid.any() else math.inf

    def on_handle(self, msg: HandleState):
        prev = self.last_handle
        pressed = lambda field: getattr(msg, field) and not (prev and getattr(prev, field))  # noqa: E731

        if pressed('faster') and self.level < len(self.levels) - 1:
            self.level += 1
            self.say(f'Pace: {self.level_names[self.level]}.')
        if pressed('slower') and self.level > 0:
            self.level -= 1
            self.say(f'Pace: {self.level_names[self.level]}.')
        if pressed('stop'):
            self.paused = not self.paused
            self.say('Paused.' if self.paused else 'Resuming.')

        # grip_force < 0 means no force sensor: don't require a grip
        self.grip_ok = msg.grip_force < 0.0 or msg.grip_force >= self.min_grip
        self.last_handle = msg
        self.last_handle_time = self.get_clock().now()

    # ---------- output ----------
    def update(self):
        speed = self.levels[self.level]

        handle_alive = (self.last_handle_time is not None and
                        (self.get_clock().now() - self.last_handle_time).nanoseconds * 1e-9
                        < self.handle_timeout)
        if self.paused or not handle_alive or not self.grip_ok:
            speed = 0.0

        d = self.front_distance
        if d <= self.stop_dist:
            speed = 0.0
            self.warn_obstacle()
        elif d < self.slow_dist:
            speed *= (d - self.stop_dist) / (self.slow_dist - self.stop_dist)

        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = max(speed, self.stopped_speed)
        self.limit_pub.publish(msg)

    def warn_obstacle(self):
        now = self.get_clock().now()
        if (self.last_warn_time is None or
                (now - self.last_warn_time).nanoseconds * 1e-9 > self.warn_cooldown):
            self.last_warn_time = now
            self.urgent_pub.publish(String(data='Stop. Obstacle ahead.'))

    def say(self, text):
        self.speech_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = PaceControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
