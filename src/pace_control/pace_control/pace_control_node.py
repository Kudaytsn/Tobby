"""pace_control: walking speed from the handle + lidar -> Nav2 /speed_limit.

Subscribes:
  /scan          (sensor_msgs/LaserScan)              LD19 lidar
  /handle/state  (guide_dog_interfaces/HandleState)   handle_driver
Publishes:
  /speed_limit   (nav2_msgs/SpeedLimit)  absolute m/s, read by Nav2 controller_server
  /speech        (std_msgs/String)       "Pace: slow" etc.
  /speech/low    (std_msgs/String)       "Obstacle ahead" etc.: only if the speaker is free
                                         (urgent_warnings: true -> /speech/urgent, interrupts)

Speed = chosen pace level
        -> matched to the user (follow_user): the rear lidar finds the user's legs
           behind the robot (follow.py). Lagging -> slower / wait, catching up ->
           faster, not found -> 0
        x 0 if the user lets go of the handle or pressed stop
        x ramp down to 0 between slow_distance and stop_distance of an obstacle
          IN THE ROBOT'S PATH (corridor ahead, distances from the front edge, see obstacles.py)

BRAKE (brake_drive: true): driving commands go THROUGH this node.
  /cmd_vel_joy (joystick, remapped in guide_dog.launch.py) -> /cmd_vel (wheels)
  HARD STOP: forward is blocked as soon as an obstacle in the path is within
  stop_distance, and stays blocked (latched, lidar noise can't release it) until
  the path is clear past stop_distance + brake_release for brake_clear_time s.
  Reverse and turning always pass, so you can back away / turn. No lidar for
  brake_scan_timeout s -> forward blocked. "Stop. Obstacle ahead." only when the
  brake stops you while pushing forward (once). brake_slow_down: true = old ramp.
  ROUTE: /cmd_vel_nav (route follower, guide_nav/route_node.py). route_node goes
  round obstacles itself, so here only an EMERGENCY stop (nav_stop_distance 0 = OFF): something within
  nav_stop_distance in a strip nav_half_width wide, or no lidar -> no forward (it
  may still turn on the spot), says "Stop. Obstacle ahead." if still blocked after 1 s, logged as "EMERGENCY STOP ...". Moving the joystick
  is IGNORED while the route runs (started with A, also while it waits for RT);
  after pause / arrival the sticks work again.
  DODGE (dodge: true): holding forward toward an obstacle closer than
  dodge_distance -> it steers itself to the smallest turn (15 deg steps, keeps the
  side it chose) whose path is free for dodge_clear m, slower while turning, and
  turns on the spot if already at the stop line. No free direction -> hard stop
  + "Stop. Obstacle ahead.". Your own turning is multiplied by turn_gain.

Also publishes /pace/status (std_msgs/String) for debugging, e.g.
  "tracking 0.72 m (lag +0.03) -> 0.45 m/s (in step)"

NOTE: in Nav2, speed_limit == 0.0 means "NO limit". So "stopped" is sent as
`stopped_speed` (a tiny positive value). This is NOT a safety stop: for that,
also run the Nav2 collision_monitor, which can really stop the base.
"""
import dataclasses
import math

import numpy as np
import rclpy
from guide_dog_interfaces.msg import HandleState
from nav2_msgs.msg import SpeedLimit
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from pace_control.follow import FollowConfig, PaceFollower, UserTracker, scan_to_xy
from pace_control.obstacles import (Corridor, Footprint, best_heading, drop_robot,
                                    heading_free, nearest_ahead)


class PaceControl(Node):

    def __init__(self):
        super().__init__('pace_control')
        self.declare_parameter('pace_levels', [0.3, 0.5, 0.7])  # m/s: slow, normal, fast
        self.declare_parameter('pace_names', ['slow', 'normal', 'fast'])
        self.declare_parameter('start_level', 1)
        self.declare_parameter('lidar_yaw_offset_deg', 0.0)   # if LD19 is not mounted facing forward
        self.declare_parameter('min_range', 0.10)             # m, closer = the robot itself (mount posts)
        self.declare_parameter('stop_distance', 0.4)          # m from the FRONT EDGE
        self.declare_parameter('slow_distance', 1.2)          # m from the FRONT EDGE
        for f in dataclasses.fields(Footprint):               # robot.front etc., see obstacles.py
            self.declare_parameter('robot.' + f.name, f.default)
        for f in dataclasses.fields(Corridor):                # corridor.half_width etc.
            self.declare_parameter('corridor.' + f.name, f.default)
        # Obstacle / user-tracking sentences are LOW priority: spoken only when the
        # speaker is free, so they never cut off sign reading. True = interrupt (old).
        self.declare_parameter('urgent_warnings', False)
        self.declare_parameter('min_grip_force', 2.0)         # N
        self.declare_parameter('handle_timeout', 0.5)         # s without handle msg -> stop
        self.declare_parameter('warn_cooldown', 4.0)          # s between obstacle warnings
        self.declare_parameter('stopped_speed', 0.01)         # m/s, see NOTE above
        self.declare_parameter('rate', 10.0)                  # Hz
        self.declare_parameter('follow_user', True)           # match speed to the user (rear lidar)
        for f in dataclasses.fields(FollowConfig):            # follow.zone_max etc., see follow.py
            self.declare_parameter('follow.' + f.name, f.default)
        self.declare_parameter('brake_drive', True)           # filter /cmd_vel_joy -> /cmd_vel
        self.declare_parameter('brake_in', '/cmd_vel_joy')
        self.declare_parameter('brake_out', '/cmd_vel')
        self.declare_parameter('brake_in_nav', '/cmd_vel_nav')  # route follower, same brake
        self.declare_parameter('joy_hold', 1.0)               # s the joystick keeps control after use
        self.declare_parameter('brake_slow_down', False)      # True: ramp down from slow_distance
        self.declare_parameter('brake_creep', 0.05)           # m/s, min speed in that ramp
        self.declare_parameter('brake_release', 0.15)         # m past stop_distance to un-block
        self.declare_parameter('brake_clear_time', 0.5)       # s it must stay clear to un-block
        self.declare_parameter('brake_scan_timeout', 0.5)     # s without /scan -> no forward
        # Route follower (/cmd_vel_nav): it goes round obstacles itself (guide_nav/avoid.py),
        # so here only an EMERGENCY stop: closer, in a strip as wide as the robot.
        self.declare_parameter('nav_stop_distance', 0.25)     # m from the front edge
        self.declare_parameter('nav_half_width', 0.18)        # m: strip checked straight ahead
        self.declare_parameter('turn_gain', 1.5)              # x joystick turning speed
        self.declare_parameter('dodge', True)                 # steer around obstacles
        self.declare_parameter('dodge_distance', 1.0)         # m: start steering when closer
        self.declare_parameter('dodge_clear', 1.2)            # m free needed in the new direction
        self.declare_parameter('dodge_max_deg', 90)           # widest turn tried
        self.declare_parameter('dodge_gain', 2.0)             # rad/s per rad of turn needed
        self.declare_parameter('dodge_turn_max', 1.2)         # rad/s
        self.declare_parameter('dodge_speed', 0.6)            # x forward speed while dodging
        self.declare_parameter('dodge_min_turn', 0.8)         # rad/s: never turn gentler than this
        self.declare_parameter('dodge_speak', True)           # "Obstacle ahead. Going left."
        self.declare_parameter('return_heading', True)        # turn back to the old direction after
        self.declare_parameter('return_done_deg', 5.0)        # close enough
        self.declare_parameter('odom_topic', '/odom')         # heading; no odom -> estimated from commands

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.levels = list(gp('pace_levels'))
        self.level_names = list(gp('pace_names'))
        self.level = int(gp('start_level'))
        self.footprint = Footprint(**{f.name: gp('robot.' + f.name)
                                      for f in dataclasses.fields(Footprint)})
        self.corridor = Corridor(**{f.name: gp('corridor.' + f.name)
                                    for f in dataclasses.fields(Corridor)})
        self.urgent_warnings = gp('urgent_warnings')
        self.yaw_offset = math.radians(gp('lidar_yaw_offset_deg'))
        self.min_range = gp('min_range')
        self.stop_dist = gp('stop_distance')
        self.slow_dist = gp('slow_distance')
        self.min_grip = gp('min_grip_force')
        self.handle_timeout = gp('handle_timeout')
        self.warn_cooldown = gp('warn_cooldown')
        self.stopped_speed = gp('stopped_speed')

        self.follow_user = gp('follow_user')
        fcfg = FollowConfig(**{f.name: gp('follow.' + f.name)
                               for f in dataclasses.fields(FollowConfig)})
        self.tracker = UserTracker(fcfg)
        self.follower = PaceFollower(fcfg)
        self.follow_reason = ''
        self.last_follow_say = -1e9

        self.front_distance = math.inf
        self.paused = False
        self.grip_ok = False
        self.last_handle = None   # last HandleState (for button edge detection)
        self.last_handle_time = None
        self.last_warn_time = None

        self.limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.speech_pub = self.create_publisher(String, '/speech', 10)
        self.urgent_pub = self.create_publisher(String, '/speech/urgent', 10)
        self.low_pub = self.create_publisher(String, '/speech/low', 10)
        self.status_pub = self.create_publisher(String, '/pace/status', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(HandleState, '/handle/state', self.on_handle, 10)
        self.create_timer(1.0 / gp('rate'), self.update)

        self.brake = gp('brake_drive')
        self.brake_creep = gp('brake_creep')
        self.brake_slow_down = gp('brake_slow_down')
        self.brake_release = gp('brake_release')
        self.brake_clear_time = gp('brake_clear_time')
        self.blocked = True        # until the first scan arrives
        self.clear_since = None
        self.pushing_blocked = False
        self.brake_scan_timeout = gp('brake_scan_timeout')
        self.nav_stop = gp('nav_stop_distance')
        self.nav_corridor = Corridor(half_width=gp('nav_half_width'), length=1.0)
        self.front_nav = math.inf
        self.last_nav_log = -1e9
        self.nav_braking = False   # emergency stop active (route)
        self.nav_brake_since = None
        self.nav_brake_said = -1e9
        self.nav_free_since = None
        self.last_scan_time = None
        self.drive_cmd = None      # last command (joystick or route follower)
        self.drive_nav = False     # ... it came from the route follower
        self.joy_hold = gp('joy_hold')
        self.joy_time = -1e9       # last time the joystick asked for movement
        self.nav_time = -1e9       # last command from the route follower
        self.drive_sent = None     # forward speed we last sent to the wheels
        self.turn_gain = gp('turn_gain')
        self.dodge = gp('dodge')
        self.dodge_distance = gp('dodge_distance')
        self.dodge_clear = gp('dodge_clear')
        self.dodge_max_deg = int(gp('dodge_max_deg'))
        self.dodge_gain = gp('dodge_gain')
        self.dodge_turn_max = gp('dodge_turn_max')
        self.dodge_speed = gp('dodge_speed')
        self.dodge_min_turn = gp('dodge_min_turn')
        self.dodge_speak = gp('dodge_speak')
        self.return_heading = gp('return_heading')
        self.return_done = math.radians(gp('return_done_deg'))
        self.target_heading = None  # direction before the dodge, to turn back to
        self.odom_yaw = None
        self.odom_time = None
        self.est_yaw = 0.0          # fallback: integrated from what we send
        self.last_send_time = None
        self.last_turn = 0.0
        self.dodge_side = 0        # +1 going round on the left, -1 right, 0 not dodging
        self.drive_mode = ''       # for /pace/status
        self.xy = np.zeros((0, 2))
        if self.brake:
            self.cmd_pub = self.create_publisher(Twist, gp('brake_out'), 10)
            self.create_subscription(Twist, gp('brake_in'), self.on_drive, 10)
            self.create_subscription(Twist, gp('brake_in_nav'), self.on_nav_drive, 10)
            self.create_timer(0.05, self.brake_tick)   # re-check while an obstacle approaches
            self.create_subscription(Odometry, gp('odom_topic'), self.on_odom, 10)
            self.get_logger().info(f'brake on: {gp("brake_in")} -> {gp("brake_out")}')

    # ---------- inputs ----------
    def on_scan(self, scan: LaserScan):
        r = np.asarray(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(r)) * scan.angle_increment + self.yaw_offset
        angles = np.arctan2(np.sin(angles), np.cos(angles))  # wrap to [-pi, pi]
        xy = scan_to_xy(angles, r, max(scan.range_min, self.min_range), scan.range_max)
        self.front_distance, _ = nearest_ahead(xy, self.footprint, self.corridor)
        self.front_nav, self.front_nav_pt = nearest_ahead(xy, self.footprint, self.nav_corridor)
        self.xy = xy
        self.last_scan_time = self.now_s()

        if self.follow_user:
            # silent: the found/lost sentences blocked the obstacle warning (removed)
            self.tracker.update(xy, self.now_s())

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

    # ---------- brake: joystick -> wheels ----------
    def update_block(self):
        """HARD STOP with a latch, so lidar noise can't make it creep on:
        blocked as soon as something is within stop_distance; released only after
        the path has been clear beyond stop_distance + brake_release for brake_clear_time s."""
        now = self.now_s()
        blind = (self.last_scan_time is None or
                 now - self.last_scan_time > self.brake_scan_timeout)
        d = self.front_distance
        if blind or d <= self.stop_dist:
            self.blocked = True
            self.clear_since = None
        elif self.blocked:
            if d > self.stop_dist + self.brake_release:
                if self.clear_since is None:
                    self.clear_since = now
                elif now - self.clear_since >= self.brake_clear_time:
                    self.blocked = False
            else:
                self.clear_since = None
        return self.blocked

    def brake_forward(self, x):
        """Allowed forward speed for a wanted forward speed x (m/s)."""
        blocked = self.update_block()
        if x <= 0.0:
            return x                                   # reverse / standing: always OK
        if blocked:
            return 0.0
        d = self.front_distance
        if self.brake_slow_down and d < self.slow_dist:  # optional gentle slow-down (off)
            f = (d - self.stop_dist) / (self.slow_dist - self.stop_dist)
            return max(x * f, min(x, self.brake_creep))
        return x

    def drive_filter(self, x, z, nav=False):
        """Joystick (forward x m/s, turn z rad/s) -> what the wheels get, and a mode text.
        Pushing forward toward an obstacle: steer around it (smallest free turn,
        keeping the side once chosen); no way round -> hard stop.
        nav=True: the command is from the route follower: no turn_gain, no dodge,
        and blocked means no forward (turning on the spot is allowed)."""
        blocked = self.update_block()
        if nav:
            self.dodge_side, self.target_heading = 0, None
            if self.nav_stop <= 0.0:                   # emergency stop switched off
                return x, z, ''
            fresh =(self.last_scan_time is not None and
                     self.now_s() - self.last_scan_time <= self.brake_scan_timeout)
            if x > 0.0 and (not fresh or self.front_nav <= self.nav_stop):
                now = self.now_s()
                self.nav_free_since = None
                if not self.nav_braking:
                    self.nav_brake_since = now
                self.nav_braking = True
                # brakes at once, but SAYS it only if still blocked after 1 s (someone walking
                # past is gone by then: no "obstacle" for people); again every 8 s
                if now - self.nav_brake_since >= 1.0 and now - self.nav_brake_said >= 8.0:
                    self.nav_brake_said = now
                    self.speech_pub.publish(String(data='Stop. Obstacle ahead.'))
                if now - self.last_nav_log > 1.0:      # say WHY in the log (demo.log)
                    self.last_nav_log = now
                    what = ('no lidar' if not fresh else
                            f'something {self.front_nav:.2f} m ahead at x {self.front_nav_pt[0]:.2f} '
                            f'y {self.front_nav_pt[1]:+.2f} (robot frame)')
                    self.get_logger().warn(f'EMERGENCY STOP while following the route: {what}')
                return 0.0, z, 'STOP'                  # turning on the spot is still allowed
            if self.nav_braking and x > 0.0:           # free again for 1 s: a new stop is a new event
                now = self.now_s()
                self.nav_free_since = self.nav_free_since or now
                if now - self.nav_free_since > 1.0:
                    self.nav_braking = False
                    self.nav_brake_said = -1e9
            return x, z, ''
        user_turning = abs(z) > 0.15
        z *= self.turn_gain
        if x < 0.0 or user_turning:                    # you steer / reverse: you're in charge
            self.target_heading = None
        if x <= 0.0:                                   # reverse / standing: always OK
            self.dodge_side = 0
            return x, z, ''
        fresh = (self.last_scan_time is not None and
                 self.now_s() - self.last_scan_time <= self.brake_scan_timeout)
        if self.dodge and fresh and self.front_distance < self.dodge_distance:
            theta, _ = best_heading(self.xy, self.footprint, self.corridor, self.dodge_clear,
                                    self.dodge_max_deg, prefer=self.dodge_side)
            if theta:                                  # a free direction to one side
                side = 'left' if theta > 0 else 'right'
                if self.dodge_side == 0 and self.target_heading is None:   # a new obstacle
                    if self.return_heading and not user_turning:
                        self.target_heading = self.heading()
                    if self.dodge_speak:
                        self.warn_obstacle(f'Obstacle ahead. Going {side}.')
                self.dodge_side = 1 if theta > 0 else -1
                fwd = 0.0 if blocked else x * self.dodge_speed * max(0.0, math.cos(theta))
                return fwd, self.turn_rate(theta), f'DODGE {side} {abs(math.degrees(theta)):.0f}deg'
        elif self.front_distance >= self.dodge_distance:
            self.dodge_side = 0                        # passed it: forget the side
        if blocked:
            return 0.0, z, 'STOP'
        x = self.brake_forward(x)
        if self.target_heading is not None and fresh:  # passed it: turn back
            err = self.wrap(self.target_heading - self.heading())
            if abs(err) < self.return_done:
                self.target_heading = None
                return x, z, ''
            # Turn back only once the obstacle is BEHIND us: nothing beside the robot on
            # the side we turn to, and every direction swept on the way is free.
            pts = drop_robot(self.xy, self.footprint)
            fp, side = self.footprint, (1 if err > 0 else -1)
            beside = ((pts[:, 0] > -fp.back - 0.1) & (pts[:, 0] < fp.front + 0.3)
                      & (side * pts[:, 1] > 0)
                      & (side * pts[:, 1] < self.corridor.half_width + 0.35))
            if not beside.any():
                for f in (1.0, 0.66, 0.33):
                    sweep = np.linspace(0.0, err * f, 4)[1:]
                    if all(heading_free(pts, fp, self.corridor, a) >= self.dodge_clear for a in sweep):
                        return (x * self.dodge_speed * max(0.3, math.cos(err * f)),
                                self.turn_rate(err * f), f'RETURN {math.degrees(err):+.0f}deg')
            return x, 0.0, f'RETURN wait {math.degrees(err):+.0f}deg'  # straight on until free
        return x, z, ''

    def turn_rate(self, theta):
        """Decisive turn toward theta (rad): at least dodge_min_turn, at most dodge_turn_max."""
        r = min(self.dodge_turn_max, max(self.dodge_min_turn, self.dodge_gain * abs(theta)))
        return math.copysign(r, theta)

    @staticmethod
    def wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def heading(self):
        """Robot yaw (rad): odometry if it's coming, else estimated from our commands."""
        if self.odom_time is not None and self.now_s() - self.odom_time < 0.5:
            return self.odom_yaw
        return self.est_yaw

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.odom_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom_time = self.now_s()

    def on_drive(self, msg: Twist):
        now = self.now_s()
        if now - self.nav_time < 0.5:
            return                 # the route is running (demo): the sticks are ignored
        moving = max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z)) > 0.01
        if moving:
            self.joy_time = now
        self.drive_cmd, self.drive_nav, self.drive_time = msg, False, now
        self.send_drive()

    def on_nav_drive(self, msg: Twist):
        now = self.now_s()
        self.nav_time = now
        if now - self.joy_time <= self.joy_hold:
            return                 # the joystick has the wheels
        self.drive_cmd, self.drive_nav, self.drive_time = msg, True, now
        self.send_drive()

    def brake_tick(self):
        # Keep steering / checking while forward is held. Commands stopped coming
        # (sender died / pub finished) -> stop the wheels, don't repeat forever.
        self.update_block()
        if self.drive_cmd is not None and self.now_s() - self.drive_time > 0.5:
            self.drive_cmd = None
            self.pushing_blocked = False
            self.drive_mode = ''
            self.cmd_pub.publish(Twist())
            return
        if self.drive_cmd is not None and self.drive_cmd.linear.x > 0.0:
            self.send_drive()
        else:
            self.pushing_blocked = False
            self.drive_mode = ''

    def send_drive(self):
        out = Twist()
        out.linear.x, out.angular.z, self.drive_mode = self.drive_filter(
            self.drive_cmd.linear.x, self.drive_cmd.angular.z, nav=self.drive_nav)
        out.linear.y = 0.0 if self.drive_nav else self.drive_cmd.linear.y
        self.drive_sent = out.linear.x
        self.cmd_pub.publish(out)
        now = self.now_s()                     # fallback heading estimate (no odom)
        if self.last_send_time is not None:
            self.est_yaw = self.wrap(self.est_yaw + self.last_turn * min(now - self.last_send_time, 0.2))
        self.last_send_time, self.last_turn = now, out.angular.z
        # Speak only when it has to STOP you (no way round) while you push forward,
        # once. Dodging is silent; nothing when you already let go. The route follower
        # speaks for itself ("Be careful, obstacle ahead."), so not while it drives.
        now_blocked = self.drive_mode == 'STOP'
        near = self.front_distance <= self.stop_dist + self.brake_release  # not "no lidar yet"
        if now_blocked and not self.pushing_blocked and near and not self.drive_nav:
            self.warn_obstacle()
        self.pushing_blocked = now_blocked

    # ---------- output ----------
    def update(self):
        speed = self.levels[self.level]
        if self.follow_user:
            speed, self.follow_reason = self.follower.update(self.tracker.lag, speed, self.now_s())

        handle_alive = (self.last_handle_time is not None and
                        (self.get_clock().now() - self.last_handle_time).nanoseconds * 1e-9
                        < self.handle_timeout)
        if self.paused or not handle_alive or not self.grip_ok:
            speed = 0.0
            self.follower.speed = 0.0   # after a pause, ramp up gently again

        d = self.front_distance
        if d <= self.stop_dist:
            speed = 0.0
            if not self.brake:         # with the brake, it speaks (see send_drive)
                self.warn_obstacle()
        elif d < self.slow_dist:
            speed *= (d - self.stop_dist) / (self.slow_dist - self.stop_dist)

        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = max(speed, self.stopped_speed)
        self.limit_pub.publish(msg)
        self.status_pub.publish(String(data=self.status_text(speed, handle_alive)))

    def status_text(self, speed, handle_alive):
        t = self.tracker
        if not self.follow_user:
            user = 'follow off'
        elif t.locked:
            user = f'tracking {t.distance:.2f} m (lag {t.lag:+.2f}) {self.follow_reason}'
        else:
            user = 'no user'
        extra = [w for w, on in (('PAUSED', self.paused), ('NO HANDLE', not handle_alive),
                                 ('NO GRIP', not self.grip_ok)) if on]
        front = f'{self.front_distance:.2f} m' if self.front_distance < math.inf else 'clear'
        drive = f' | drive {self.drive_mode}' if self.drive_mode else ''
        return f'{user} | front {front}{drive} | -> {speed:.2f} m/s {" ".join(extra)}'

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def warn_obstacle(self, text='Stop. Obstacle ahead.'):
        now = self.get_clock().now()
        if (self.last_warn_time is None or
                (now - self.last_warn_time).nanoseconds * 1e-9 > self.warn_cooldown):
            self.last_warn_time = now
            self.warn(text)

    def warn(self, text):
        (self.urgent_pub if self.urgent_warnings else self.low_pub).publish(String(data=text))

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
