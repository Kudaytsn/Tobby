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
               Obstacles ON the route ahead (guide_nav/avoid.py, settings avoid.* in
               route.yaml): an object -> "Be careful, obstacle ahead." and it drives
               round it, back onto the route; a person -> "Someone walking by." and it
               waits, going round only if they stay. Walls of the saved map don't count.

Subscribes:
  /route/cmd     (std_msgs/String)  start | stop | restart | save | home (= back on START)
  /joy           (sensor_msgs/Joy)  A (joy_start_button) = start / pause,
                                    B (joy_reset_button) = robot is back on the START mark,
                                    RT held (hold_axis / hold_button) = may walk; let go ->
                                    stops at once, "Handle released. Stopping." (hold_to_walk)
  /scan          (sensor_msgs/LaserScan)  lidar, for obstacles (follow mode)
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

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from guide_nav.avoid import AvoidConfig, Avoider, MapGrid
from guide_nav.route import FollowConfig, Recorder, RouteFollower, load_route, save_route


class Route(Node):

    def __init__(self):
        super().__init__('route')
        self.declare_parameter('mode', 'follow')              # record | follow
        self.declare_parameter('route_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('cmd_topic', '/cmd_vel_nav')
        self.declare_parameter('rate', 20.0)                  # Hz
        self.declare_parameter('spacing', 0.10)               # m between recorded points
        self.declare_parameter('init_pose', 'none')           # start | origin | none
        self.declare_parameter('autostart', False)            # follow without waiting for A
        self.declare_parameter('joy_start_button', 0)         # Xbox-style A = 0; -1 = off
        self.declare_parameter('joy_reset_button', 1)         # B = "I put you back on START"; -1 = off
        self.declare_parameter('pose_timeout', 1.0)           # s: older position -> stand still
        # Hold to walk: the route only drives while RT is held (the user's grip)
        self.declare_parameter('hold_to_walk', True)
        self.declare_parameter('hold_axis', 5)                # RT as an axis (Xbox-style: 5); -1 = none
        self.declare_parameter('hold_axis_rest', 1.0)         # its value when NOT pressed
        self.declare_parameter('hold_button', -1)             # RT as a button instead (often 7); -1 = none
        self.declare_parameter('hold_timeout', 0.0)           # s without /joy -> counts as let go (0 = off)
        # Start: AMCL is told "you stand on START, give or take this much", then makes
        # settle_updates position fixes standing still (lidar vs map) before "ready".
        self.declare_parameter('init_xy_sigma', 0.30)         # m
        self.declare_parameter('init_yaw_sigma_deg', 25.0)   # deg
        self.declare_parameter('settle_updates', 12)          # fixes at 4 per second
        # A pressed at the start: refuse to go if the robot is clearly not on START
        self.declare_parameter('start_tolerance', 0.5)        # m from the START point
        self.declare_parameter('start_max_turn_deg', 60.0)    # deg off the route's direction
        for f in dataclasses.fields(FollowConfig):            # follow.speed etc., see route.py
            self.declare_parameter('follow.' + f.name, f.default)
        for f in dataclasses.fields(AvoidConfig):             # avoid.band etc., see avoid.py
            self.declare_parameter('avoid.' + f.name, f.default)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('scan_min_range', 0.22)        # m: closer = the robot itself

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode = gp('mode')
        self.file = gp('route_file')
        self.map_frame, self.base_frame = gp('map_frame'), gp('base_frame')
        self.odom_frame = gp('odom_frame')
        self.pose_timeout = gp('pose_timeout')
        self.joy_button = gp('joy_start_button')
        self.reset_button = gp('joy_reset_button')
        self.prev_joy = self.prev_reset = False
        self.hold_to_walk = gp('hold_to_walk')
        self.hold_axis, self.hold_rest = gp('hold_axis'), gp('hold_axis_rest')
        self.hold_button, self.hold_timeout = gp('hold_button'), gp('hold_timeout')
        self.grip = False          # RT held right now
        self.joy_msg_time = None
        self.said_release = False  # "Handle released" said for this let-go
        self.init_xy_sigma = gp('init_xy_sigma')
        self.init_yaw_sigma = math.radians(gp('init_yaw_sigma_deg'))
        self.settle_updates = gp('settle_updates')
        self.start_tolerance = gp('start_tolerance')
        self.start_max_turn = math.radians(gp('start_max_turn_deg'))
        self.settle = None         # position settling in progress: {'step', 'resend', 'say'}
        self.nomotion = self.create_client(Empty, 'request_nomotion_update')   # AMCL
        self.said_no_nomotion = False
        self.cfg = FollowConfig(**{f.name: gp('follow.' + f.name)
                                   for f in dataclasses.fields(FollowConfig)})

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_topic'), 10)
        self.speech_pub = self.create_publisher(String, '/speech', 10)
        self.urgent_pub = self.create_publisher(String, '/speech/urgent', 10)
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
            # Obstacles on the route: go round objects, wait for people (guide_nav/avoid.py)
            self.avoid_cfg = AvoidConfig(**{f.name: gp('avoid.' + f.name)
                                            for f in dataclasses.fields(AvoidConfig)})
            map_yaml = os.path.join(os.path.dirname(self.file), 'map.yaml')
            try:
                self.grid = MapGrid.load(map_yaml)
            except Exception as e:   # noqa: BLE001  without the map it still works, walls just count
                self.get_logger().warn(f'no map for obstacle checks ({e}): walls near the route may count as obstacles')
                self.grid = None
            self.avoider = Avoider(self.points, self.avoid_cfg, self.grid)
            self.decision = None
            self.scan_xy, self.scan_odom, self.scan_time, self.scan_new = None, None, None, False
            self.last_kind = ''
            self.scan_min = gp('scan_min_range')
            self.create_subscription(LaserScan, gp('scan_topic'), self.on_scan,
                                     qos_profile_sensor_data)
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
        self.create_timer(0.25, self.settle_tick)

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

    def on_scan(self, scan: LaserScan):
        """Lidar points into the map frame (where the route is) and the odom frame
        (smooth: to tell if something moves), kept in scan order (avoid.py finds
        blobs by order)."""
        frames = []
        for target in (self.map_frame, self.odom_frame):
            try:
                frames.append(self.tf.lookup_transform(target, scan.header.frame_id, Time()))
            except TransformException:
                frames.append(None)
        if frames[0] is None:
            return
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > max(scan.range_min, self.scan_min))             & (r < min(scan.range_max, self.avoid_cfg.max_range))
        r, a = r[ok], a[ok]

        def to(t):
            q, p = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return np.column_stack((p.x + r * np.cos(a + yaw), p.y + r * np.sin(a + yaw)))
        self.scan_xy = to(frames[0])
        self.scan_odom = to(frames[1]) if frames[1] is not None else None
        self.scan_time = self.get_clock().now().nanoseconds * 1e-9
        self.scan_new = True

    def avoid(self, now):
        """Run the obstacle check on each new scan. Returns the latest decision."""
        if self.scan_time is None or now - self.scan_time > 0.5:
            self.decision = None                  # no lidar: pace_control blocks forward anyway
            return None
        if not self.scan_new:
            return self.decision
        self.scan_new = False
        d = self.avoider.update(self.scan_xy, float(self.avoider.geom.s[self.follower.index]), now,
                                self.scan_odom)
        if d.offsets is not None:
            self.follower.set_offsets(d.offsets)
        if d.say:
            self.say(d.say)
        # every change of what it is doing goes to the log (demo.log), to find odd stops
        kind = d.status.split(' ')[0] + (' STOP' if d.stop else '')
        if kind != self.last_kind:
            self.last_kind = kind
            self.get_logger().info(f'obstacles: {d.status}{" -> STOP" if d.stop else ""}'
                                   f' (at {self.avoider.geom.s[self.follower.index]:.1f} m of the route)')
        self.decision = d
        return d

    def send_initial_pose(self):
        """Tell AMCL where the robot stands, until it answers with a position."""
        if self.init_xyyaw is None or self.located:
            return
        self.publish_initial_pose()

    def begin_settle(self, say, resend):
        """Standing still on START: (resend the START pose,) let AMCL fix the position
        settle_updates times from the lidar, THEN say `say` (and accept A)."""
        self.settle = {'step': 0, 'resend': resend, 'say': say}

    def settle_tick(self):
        st = self.settle
        if st is None:
            return
        st['step'] += 1
        if st['resend'] and st['step'] <= 2:              # twice, in case one is missed
            self.publish_initial_pose()
            return
        if st['step'] <= (2 if st['resend'] else 0) + self.settle_updates:
            if self.nomotion.service_is_ready():
                self.nomotion.call_async(Empty.Request())
            elif not self.said_no_nomotion:
                self.said_no_nomotion = True
                self.get_logger().warn('AMCL request_nomotion_update not available: no settling')
            return
        self.settle = None
        pose = self.pose()
        if pose is not None:
            self.get_logger().info(f'position settled: x {pose[0]:.2f} y {pose[1]:.2f} '
                                   f'yaw {math.degrees(pose[2]):.0f} deg')
        self.say(st['say'])
        if self.autostart and st['say'] == 'Route ready.':
            self.start()

    def publish_initial_pose(self):
        x, y, yaw = self.init_xyyaw
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = self.init_xy_sigma ** 2
        msg.pose.covariance[35] = self.init_yaw_sigma ** 2
        self.init_pub.publish(msg)

    # ---------- commands ----------
    def on_joy(self, msg: Joy):
        down = lambda b: 0 <= b < len(msg.buttons) and msg.buttons[b] == 1  # noqa: E731
        a, b = down(self.joy_button), down(self.reset_button)
        self.joy_msg_time = self.get_clock().now().nanoseconds * 1e-9
        held = down(self.hold_button)
        if 0 <= self.hold_axis < len(msg.axes):
            off = abs(msg.axes[self.hold_axis] - self.hold_rest)   # 0 = resting, 2 = fully pressed
            held = held or off > (0.6 if self.grip else 1.0)       # a bit of hysteresis
        self.set_grip(held)
        if a and not self.prev_joy and self.mode == 'follow':
            self.stop('Paused.') if self.active else self.start()
        if b and not self.prev_reset and self.mode == 'follow':
            self.back_to_start()
        self.prev_joy, self.prev_reset = a, b

    def set_grip(self, held):
        if held == self.grip:
            return
        self.grip = held
        self.get_logger().info('RT ' + ('held' if held else 'LET GO'))
        if not (self.hold_to_walk and self.active):
            return
        if held:
            self.said_release = False
            self.say("Let's go.")
        else:
            self.cmd_pub.publish(Twist())                 # stop at once
            if not self.said_release:
                self.said_release = True
                self.say_urgent('Handle released. Stopping.')

    def gripped(self, now):
        if not self.hold_to_walk:
            return True
        if self.hold_timeout > 0 and (self.joy_msg_time is None
                                      or now - self.joy_msg_time > self.hold_timeout):
            self.set_grip(False)                          # gamepad gone quiet = let go
        return self.grip

    def back_to_start(self):
        """The robot was carried back to the START mark: route from the top, and
        tell AMCL it stands on the start again."""
        self.stop()
        self.follower = RouteFollower(self.points, self.cfg)
        self.avoider = Avoider(self.points, self.avoid_cfg, self.grid)
        self.decision = None
        self.begin_settle('Back at start. Press A to go.', resend=True)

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
        elif cmd == 'home':
            self.back_to_start()

    def start(self, from_beginning=False):
        if from_beginning or self.follower.s[-1] - self.follower.s[self.follower.index] \
                <= self.cfg.goal_tolerance:
            self.follower = RouteFollower(self.points, self.cfg)   # finished: from the top
            self.avoider = Avoider(self.points, self.avoid_cfg, self.grid)
            self.decision = None
        if not self.located or self.settle is not None:
            self.say('I do not know where I am yet.')
            return
        pose = self.pose()
        if pose is None:
            self.say('I do not know where I am yet.')
            return
        if self.follower.index == 0:                      # at the start: really on START?
            p0 = self.points[0]
            k = next((i for i, s in enumerate(self.follower.s) if s >= 0.3), len(self.points) - 1)
            heading = math.atan2(self.points[k][1] - p0[1], self.points[k][0] - p0[0])
            dist = math.hypot(pose[0] - p0[0], pose[1] - p0[1])
            turn = math.atan2(math.sin(pose[2] - heading), math.cos(pose[2] - heading))
            self.get_logger().info(f'START check: {dist:.2f} m from START, '
                                   f'{math.degrees(turn):+.0f} deg off the route direction')
            if dist > self.start_tolerance or abs(turn) > self.start_max_turn:
                self.get_logger().warn('START refused: not on the START mark (or position wrong)')
                self.say('Please check my start position, then press B.')
                return
        self.active = True
        self.say('Starting the route.')
        if self.hold_to_walk and not self.grip:
            self.said_release = True                      # don't also say "Handle released"
            self.say('Hold the trigger to walk.')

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
                    self.begin_settle('Route ready.', resend=False)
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

        if not self.gripped(now):              # hold to walk: RT not held -> stand still
            self.cmd_pub.publish(Twist())      # (keeps the sticks locked out too)
            self.status = 'waiting: hold RT to walk'
            return

        d = self.avoid(now)                    # obstacles: may shift the route sideways
        c = self.follower.update(*pose)
        v, w = c.v, c.w
        if d is not None:
            if d.stop:
                v = w = 0.0
            else:
                v, w = v * d.factor, w * d.factor
        self.status = (f'{c.state} {c.index}/{len(self.points)} | {c.xtrack:.2f} m off '
                       f'| {c.remaining:.1f} m left | v {v:.2f} w {w:+.2f}'
                       + (f' | {d.status}' if d is not None and d.status else ''))
        if c.state == 'done':
            self.stop('We have arrived.')
        elif c.state == 'off_route':
            self.stop('I am off the route. Stopping.')
        else:
            out = Twist()
            out.linear.x, out.angular.z = v, w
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

    def say_urgent(self, text):
        """Cuts off whatever is being said (speaker /speech/urgent)."""
        self.get_logger().info(text)
        self.urgent_pub.publish(String(data=text))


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
