"""sign_reader: Waveshare pan-tilt camera -> text signs read out to the user (OCR only).

Press the gamepad Y button (or the handle's "read signs" button, or publish
/sign_reader/read):
  1. SCAN: the gimbal sweeps from left to right in steps. At each step a fast
     text DETECTOR (RapidOCR detection only, no reading) checks the frame.
  2. STOP: as soon as text is found, the gimbal stops and turns to centre it.
  3. READ: a few sharp frames are OCR'd, text seen in most of them is kept and
     read out with its direction ("On your left: EXIT."). The camera keeps
     looking at the sign for `hold_after_read` s, then goes back to the front.
     False alarm (nothing readable) -> the sweep goes on.
  Without the gimbal (enable_gimbal: false) it just reads straight ahead.
  Optional: also do this automatically whenever the robot has stopped.

Subscribes:
  image_topic         (sensor_msgs/Image)                pan-tilt USB camera
  /cmd_vel            (geometry_msgs/Twist)              to know if we're moving
  /handle/state       (guide_dog_interfaces/HandleState) read_signs button
  /joy                (sensor_msgs/Joy)                  gamepad button joy_read_button
  /sign_reader/read   (std_msgs/Empty)                   same, for testing
Publishes:
  /speech             (std_msgs/String)                  -> speaker
  /ugv/joint_states   (sensor_msgs/JointState)           -> Waveshare ugv_driver
                                                            -> ESP32 gimbal (T:134)

Setup: pip install rapidocr_onnxruntime onnxruntime

Angle convention in this file: pan > 0 = left, tilt > 0 = up (degrees).
`pan_sign` / `tilt_sign` flip this if the real gimbal turns the other way.
"""
import math
import time

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from guide_dog_interfaces.msg import HandleState
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState, Joy
from std_msgs.msg import Empty, String

from .vision import ocr_lines, sharpness, similar, text_boxes, vote_lines


# ---------------------------------------------------------------- node
class SignReader(Node):

    def __init__(self):
        super().__init__('sign_reader')
        params = {
            'image_topic': '/image_raw',
            'rate': 5.0,                     # Hz, steps of the read/scan job
            'camera_hfov_deg': 65.0,         # horizontal field of view, for directions
            # text signs (OCR)
            'ocr_confidence': 0.7,
            'min_text_length': 3,
            'min_sharpness': 60.0,           # Laplacian variance; tune on real frames
            'burst_frames': 3,               # sharp frames OCR'd per camera position
            'joy_read_button': 3,            # gamepad button that reads signs (Xbox-style Y = 3; -1 = off)
            'auto_read_when_stopped': False,
            'stopped_time': 2.0,             # s without motion before an auto read
            'text_cooldown': 60.0,           # auto reads: don't repeat the same text
            # gimbal
            'enable_gimbal': False,          # turn on once directions are verified
            'gimbal_topic': '/ugv/joint_states',
            'pan_joint': 'pt_base_link_to_pt_link1',
            'tilt_joint': 'pt_link1_to_pt_link2',
            'pan_sign': 1.0,
            'tilt_sign': 1.0,
            'pan_limit_deg': 90.0,
            'tilt_min_deg': -30.0,
            'tilt_max_deg': 60.0,
            'walk_tilt_deg': 10.0,           # look slightly up while walking
            'scan_from_deg': 80.0,           # sweep starts here (left) ...
            'scan_to_deg': -80.0,            # ... and ends here (right)
            'scan_step_deg': 20.0,           # < camera_hfov_deg so views overlap
            'scan_tilt_deg': 15.0,           # tilt of the left-right sweep
            'scan_up_down_deg': [45.0, -15.0],  # then these tilts straight ahead (up, down)
            'camera_vfov_deg': 40.0,         # vertical field of view, to centre on text
            'settle_time': 0.5,              # s to wait after moving the gimbal
            'detect_width': 960,             # px: frame shrunk to this for the fast text check
            'min_text_height': 12,           # px (in detect_width image): smaller = ignored
            'center_on_text': True,          # turn to the text before reading it
            'hold_after_read': 3.0,          # s to keep looking at the sign after reading
            'scan_continue': False,          # True: after a sign, keep sweeping for more
        }
        for name, default in params.items():
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.hfov = g('camera_hfov_deg')
        self.ocr_conf = g('ocr_confidence')
        self.min_len = g('min_text_length')
        self.min_sharp = g('min_sharpness')
        self.burst = g('burst_frames')
        self.auto_read = g('auto_read_when_stopped')
        self.stopped_time = g('stopped_time')
        self.text_cooldown = g('text_cooldown')
        self.gimbal_on = g('enable_gimbal')
        self.joints = [g('pan_joint'), g('tilt_joint')]
        self.signs = (g('pan_sign'), g('tilt_sign'))
        self.pan_limit = g('pan_limit_deg')
        self.tilt_range = (g('tilt_min_deg'), g('tilt_max_deg'))
        self.walk_tilt = g('walk_tilt_deg')
        self.scan_from, self.scan_to = g('scan_from_deg'), g('scan_to_deg')
        self.scan_step = abs(g('scan_step_deg'))
        self.scan_tilt = g('scan_tilt_deg')
        self.scan_up_down = list(g('scan_up_down_deg'))
        self.vfov = g('camera_vfov_deg')
        self.settle_time = g('settle_time')
        self.detect_width = g('detect_width')
        self.min_text_h = g('min_text_height')
        self.center_on_text = g('center_on_text')
        self.hold_after_read = g('hold_after_read')
        self.scan_continue = g('scan_continue')

        self.bridge = CvBridge()
        self.ocr = self._load_ocr()

        self.frame_msg = None      # latest Image, written by the camera thread
        self.frame_count = 0
        self.pan, self.tilt = 0.0, 0.0
        self.job = None            # running read-signs generator, if any
        self.last_said = {}        # key -> time.monotonic() it was spoken
        self.last_motion = time.monotonic()
        self.auto_done = False
        self.prev_read_button = False
        self.joy_button = g('joy_read_button')
        self.prev_joy = False
        self.gimbal_homed = False

        self.speech_pub = self.create_publisher(String, '/speech', 10)
        self.gimbal_pub = self.create_publisher(JointState, g('gimbal_topic'), 10)
        # Camera gets its own thread so frames keep arriving while OCR runs.
        self.create_subscription(Image, g('image_topic'), self.on_image,
                                 qos_profile_sensor_data,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(HandleState, '/handle/state', self.on_handle, 10)
        self.create_subscription(Empty, '/sign_reader/read', lambda _: self.start_read(), 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_timer(1.0 / g('rate'), self.tick)

        self.get_logger().info(
            f'Camera {g("image_topic")}, OCR {"on" if self.ocr else "off"}, gimbal {"on" if self.gimbal_on else "off"}')

    def _load_ocr(self):
        try:
            from rapidocr_onnxruntime import RapidOCR
            return RapidOCR()
        except ImportError:
            self.get_logger().error('pip install rapidocr_onnxruntime  (text reading is off)')
            return None

    # ------------------------------------------------------------ inputs
    def on_image(self, msg: Image):
        self.frame_msg = msg
        self.frame_count += 1

    def latest_frame(self):
        msg = self.frame_msg
        return None if msg is None else self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def on_cmd_vel(self, msg: Twist):
        if abs(msg.linear.x) > 0.02 or abs(msg.angular.z) > 0.05:
            self.last_motion = time.monotonic()
            self.auto_done = False

    def on_handle(self, msg: HandleState):
        if msg.read_signs and not self.prev_read_button:
            self.start_read()
        self.prev_read_button = msg.read_signs

    def on_joy(self, msg: Joy):
        b = self.joy_button
        pressed = 0 <= b < len(msg.buttons) and msg.buttons[b] == 1
        if pressed and not self.prev_joy:
            self.start_read()
        self.prev_joy = pressed

    # ------------------------------------------------------------ output
    def say(self, text):
        self.get_logger().info(f'-> "{text}"')
        self.speech_pub.publish(String(data=text))

    def say_once(self, key, text, cooldown):
        now = time.monotonic()
        last = self.last_said.get(key)
        if last is None or now - last >= cooldown:
            self.last_said[key] = now
            self.say(text)

    @staticmethod
    def where(bearing_deg):
        if bearing_deg > 20:
            return 'on your left'
        if bearing_deg < -20:
            return 'on your right'
        return 'ahead'

    def bearing(self, box, width):
        cx = (box[0] + box[2]) / 2
        return self.pan + (0.5 - cx / width) * self.hfov

    def point(self, pan, tilt):
        if not self.gimbal_on:
            return  # camera stays where it is; directions assume it faces ahead
        self.pan = max(-self.pan_limit, min(self.pan_limit, pan))
        self.tilt = max(self.tilt_range[0], min(self.tilt_range[1], tilt))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joints
        msg.position = [math.radians(self.pan * self.signs[0]),
                        math.radians(self.tilt * self.signs[1])]
        self.gimbal_pub.publish(msg)

    # ------------------------------------------------------------ main loop
    def tick(self):
        if not self.gimbal_homed:
            self.point(0.0, self.walk_tilt)
            self.gimbal_homed = True

        if self.job is not None:
            try:
                next(self.job)
            except StopIteration:
                self.job = None
                self.point(0.0, self.walk_tilt)
            return

        stopped_for = time.monotonic() - self.last_motion
        if self.auto_read and not self.auto_done and stopped_for > self.stopped_time:
            self.auto_done = True
            self.start_read(auto=True)
            return

    # ------------------------------------------------------------ text signs
    def start_read(self, auto=False):
        if self.ocr is None:
            if not auto:
                self.say('Sign reading is not available.')
            return
        if self.job is not None:
            return
        if not auto:
            self.say('Looking for signs.')
        self.job = self.read_job(auto)

    def wait(self, seconds):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            yield

    def new_frame(self, timeout=3.0):
        """Generator: waits for a frame taken AFTER now; result in self.got_frame."""
        seen, t0 = self.frame_count, time.monotonic()
        self.got_frame = None
        while time.monotonic() - t0 < timeout:
            yield
            if self.frame_count != seen:
                self.got_frame = self.latest_frame()
                return

    def read_here(self):
        """Generator: OCR a burst of sharp frames at the current camera position;
        result (voted lines) in self.got_lines."""
        frames_lines = []
        t0 = time.monotonic()
        while len(frames_lines) < self.burst and time.monotonic() - t0 < 5.0:
            yield from self.new_frame()
            frame = self.got_frame
            if frame is not None and sharpness(frame) >= self.min_sharp:
                frames_lines.append(self.ocr_lines(frame))
        self.got_lines = vote_lines(frames_lines)

    def scan_points(self):
        """Quick sweep: LEFT -> RIGHT at scan_tilt, then UP and DOWN straight ahead."""
        step = self.scan_step if self.scan_to >= self.scan_from else -self.scan_step
        n = int(abs(self.scan_to - self.scan_from) // self.scan_step)
        points = [(self.scan_from + i * step, self.scan_tilt) for i in range(n + 1)]
        return points + [(0.0, t) for t in self.scan_up_down]

    def elevation(self, box, height):
        cy = (box[1] + box[3]) / 2
        return self.tilt + (0.5 - cy / height) * self.vfov

    def read_job(self, auto):
        """Generator: each tick() runs it one step, so nothing blocks for long."""
        announced = []
        points = self.scan_points() if self.gimbal_on else [None]
        for point in points:
            if point is not None:                     # SCAN: fast text check here
                pan, tilt = point
                self.point(pan, tilt)
                yield from self.wait(self.settle_time)
                yield from self.new_frame()
                frame = self.got_frame
                if frame is None:
                    continue
                boxes = text_boxes(self.ocr, frame, self.detect_width, self.min_text_h)
                if not boxes:
                    continue
                self.get_logger().info(f'text spotted at pan {pan:+.0f} tilt {tilt:+.0f}')
                if self.center_on_text:                # STOP: turn to the biggest text
                    big = max(boxes, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
                    h, w = frame.shape[:2]
                    self.point(self.bearing(big, w), self.elevation(big, h))
                    yield from self.wait(self.settle_time)

            yield from self.read_here()               # READ
            lines = [t for t in self.got_lines
                     if not any(similar(t, a) for a in announced)]  # overlap between views
            if not lines:
                continue                              # false alarm: keep sweeping
            announced += lines
            text = '. '.join(lines)
            where = self.where(self.pan) if self.gimbal_on else None
            sentence = f'{where.capitalize()}: {text}.' if where else f'Sign says: {text}.'
            if auto:
                self.say_once(('text', text.lower()), sentence, self.text_cooldown)
            else:
                self.say(sentence)
            if self.gimbal_on:
                yield from self.wait(self.hold_after_read)  # keep looking at the sign
            if not self.scan_continue:
                break

        if not announced and not auto:
            self.say('I could not find any readable signs.')

    def ocr_lines(self, frame):
        return ocr_lines(self.ocr, frame, self.ocr_conf, self.min_len)

def main(args=None):
    rclpy.init(args=args)
    node = SignReader()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
