"""route: teach-and-repeat. Records the course while you drive it by joystick,
later drives the same course by itself.

Where the robot is comes from TF map -> base_footprint:
  teaching   slam_gmapping (builds the map from lidar + wheel odometry)
  following  AMCL (finds the robot in the saved map from lidar + wheel odometry)
Both are started by guide_dog_bringup/launch/route.launch.py.

mode: record   keeps a pose every `spacing` m in route_file (saved every few
               seconds, on "save" and on Ctrl-C)
mode: follow   loads route_file, waits for the gamepad A button (or "start"),
               then publishes driving commands on /cmd_vel_nav. pace_control passes
               them to the wheels with the obstacle HARD STOP applied; moving the
               joystick always takes over.

Subscribes:
  /route/cmd     (std_msgs/String)  start | stop | restart | save
  /joy           (sensor_msgs/Joy)  joy_start_button = start / pause
Publishes:
  /cmd_vel_nav   (geometry_msgs/Twist)
  /initialpose   (PoseWithCovarianceStamped) tells AMCL where the robot starts
                 (init_pose: start = first route point, origin = where teaching began)
  /route/status  (std_msgs/String)  e.g. "drive 120/431 | 0.04 m off | 31.0 m left"
  /speech        (std_msgs/String)
"""
import dataclasses
import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from guide_nav.route import FollowConfig, Recorder, RouteFollower, load_route, save_route


class Route(Node):

    def __init__(self):
        super().__init__('route')
        self.declare_parameter('mode', 'follow')              # record | follow
        self.declare_parameter('route_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('cmd_topic', '/cmd_vel_nav')
        self.declare_parameter('rate', 20.0)                  # Hz
        self.declare_parameter('spacing', 0.10)               # m between recorded points
        self.declare_parameter('init_pose', 'none')           # start | origin | none
        self.declare_parameter('autostart', False)            # follow without waiting for A
        self.declare_parameter('joy_start_button', 0)         # Xbox-style A = 0; -1 = off
        self.declare_parameter('pose_timeout', 1.0)           # s: older position -> stand still
        for f in dataclasses.fields(FollowConfig):            # follow.speed etc., see route.py
            self.declare_parameter('follow.' + f.name, f.default)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode = gp('mode')
        self.file = gp('route_file')
        self.map_frame, self.base_frame = gp('map_frame'), gp('base_frame')
        self.pose_timeout = gp('pose_timeout')
        self.joy_button = gp('joy_start_button')
        self.prev_joy = False
        self.cfg = FollowConfig(**{f.name: gp('follow.' + f.name)
                                   for f in dataclasses.fields(FollowConfig)})

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_topic'), 10)
        self.speech_pub = self.create_publisher(String, '/speech', 10)
        self.status_pub = self.create_publisher(String, '/route/status', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(String, '/route/cmd', self.on_cmd, 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)

        self.status = 'starting'
        self.located = False       # have we ever had a position?
        self.lost_since = None
        self.said_lost = False
        self.active = False
        self.follower = None
        self.recorder = None
        self.saved_count = 0

        self.init_xyyaw = None
        if self.mode == 'record':
            self.recorder = Recorder(gp('spacing'))
            if os.path.exists(self.file):   # keep the previous recording
                os.replace(self.file, self.file + '.bak')
            if gp('init_pose') == 'origin':
                self.init_xyyaw = (0.0, 0.0, 0.0)
            self.create_timer(5.0, self.save)
            self.get_logger().info(f'RECORDING to {self.file}: drive the course now')
        else:
            self.points = load_route(self.file)
            self.follower = RouteFollower(self.points, self.cfg)
            if gp('init_pose') == 'start':
                self.init_xyyaw = self.points[0]
            elif gp('init_pose') == 'origin':
                self.init_xyyaw = (0.0, 0.0, 0.0)
            self.autostart = gp('autostart')
            self.get_logger().info(f'route: {len(self.points)} points, '
                                   f'{self.follower.s[-1]:.1f} m, from {self.file}')
        self.create_timer(1.0 / gp('rate'), self.tick)
        self.create_timer(0.5, lambda: self.status_pub.publish(String(data=self.status)))
        self.create_timer(2.0, self.send_initial_pose)

    # ---------- position ----------
    def pose(self):
        """(x, y, yaw) in the map, or None if unknown / too old."""
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        if age > self.pose_timeout:
            return None
        q, p = t.transform.rotation, t.transform.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw

    def send_initial_pose(self):
        """Tell AMCL where the robot stands, until it answers with a position."""
        if self.init_xyyaw is None or self.located:
            return
        x, y, yaw = self.init_xyyaw
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25 ** 2   # +-0.25 m
        msg.pose.covariance[35] = math.radians(15.0) ** 2             # +-15 deg
        self.init_pub.publish(msg)

    # ---------- commands ----------
    def on_joy(self, msg: Joy):
        b = self.joy_button
        pressed = 0 <= b < len(msg.buttons) and msg.buttons[b] == 1
        if pressed and not self.prev_joy and self.mode == 'follow':
            self.stop('Paused.') if self.active else self.start()
        self.prev_joy = pressed

    def on_cmd(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == 'save' and self.mode == 'record':
            self.save()
        elif self.mode != 'follow':
            return
        elif cmd == 'start':
            self.start()
        elif cmd == 'restart':
            self.start(from_beginning=True)
        elif cmd in ('stop', 'pause'):
            self.stop('Paused.')

    def start(self, from_beginning=False):
        if from_beginning or self.follower.s[-1] - self.follower.s[self.follower.index] \
                <= self.cfg.goal_tolerance:
            self.follower = RouteFollower(self.points, self.cfg)   # finished: from the top
        if not self.located:
            self.say('I do not know where I am yet.')
            return
        self.active = True
        self.say('Starting the route.')

    def stop(self, text=None):
        self.active = False
        self.cmd_pub.publish(Twist())
        if text:
            self.say(text)

    # ---------- main loop ----------
    def tick(self):
        pose = self.pose()
        now = self.get_clock().now().nanoseconds * 1e-9
        if pose is not None:
            if not self.located:
                self.located = True
                if self.mode == 'follow':
                    self.say('Route ready.')
                    if self.autostart:
                        self.start()
            self.lost_since, self.said_lost = None, False
        elif self.lost_since is None:
            self.lost_since = now

        if self.mode == 'record':
            self.tick_record(pose)
            return
        if not self.active:
            where = f'{self.follower.index}/{len(self.points)}'
            self.status = (f'waiting for A / start at point {where}' if self.located
                           else 'no position yet (is the robot on the START mark?)')
            return
        if pose is None:                       # position gone: stand still, say it once
            self.cmd_pub.publish(Twist())
            self.status = 'NO POSITION: standing still'
            if not self.said_lost and now - self.lost_since > 2.0:
                self.said_lost = True
                self.say('I lost my position. Waiting.')
            return

        c = self.follower.update(*pose)
        self.status = (f'{c.state} {c.index}/{len(self.points)} | {c.xtrack:.2f} m off '
                       f'| {c.remaining:.1f} m left | v {c.v:.2f} w {c.w:+.2f}')
        if c.state == 'done':
            self.stop('We have arrived.')
        elif c.state == 'off_route':
            self.stop('I am off the route. Stopping.')
        else:
            out = Twist()
            out.linear.x, out.angular.z = c.v, c.w
            self.cmd_pub.publish(out)

    def tick_record(self, pose):
        if pose is None:
            self.status = 'RECORDING: no position yet'
            return
        self.recorder.add(*pose)
        self.status = (f'RECORDING {len(self.recorder.points)} points, '
                       f'{self.recorder.length():.1f} m | at x {pose[0]:.2f} y {pose[1]:.2f} '
                       f'yaw {math.degrees(pose[2]):.0f} deg')

    def save(self):
        if self.recorder is None or len(self.recorder.points) == self.saved_count:
            return
        save_route(self.file, self.recorder.points, self.map_frame)
        self.saved_count = len(self.recorder.points)
        self.get_logger().info(f'saved {self.saved_count} points '
                               f'({self.recorder.length():.1f} m) to {self.file}')

    def say(self, text):
        self.get_logger().info(text)
        self.speech_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = Route()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
