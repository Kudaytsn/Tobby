"""sign_reader: Waveshare pan-tilt camera -> signs spoken to the user.

Two jobs:
  1. Symbol signs (always on): a YOLO model finds stop signs and traffic
     lights in every frame. A sign is spoken once it shows up in
     `vote_min` of the last `vote_window` frames, with its direction.
  2. Text signs (on demand): when the user presses the handle's "read signs"
     button (or /sign_reader/read is published), the camera sweeps
     left / ahead / right. At each stop it takes a few sharp frames, runs
     OCR, keeps text seen in most of them, and reads it out.
     Optional: also do this automatically whenever the robot has stopped.

Subscribes:
  image_topic         (sensor_msgs/Image)                pan-tilt USB camera
  /cmd_vel            (geometry_msgs/Twist)              to know if we're moving
  /handle/state       (guide_dog_interfaces/HandleState) read_signs button
  /sign_reader/read   (std_msgs/Empty)                   same, for testing
Publishes:
  /speech             (std_msgs/String)                  -> speaker
  /ugv/joint_states   (sensor_msgs/JointState)           -> Waveshare ugv_driver
                                                            -> ESP32 gimbal (T:134)

Setup:
  pip install rapidocr_onnxruntime onnxruntime
  YOLO model: on your Mac  `pip install ultralytics`, then
      yolo export model=yolo11n.pt format=onnx imgsz=640
  and copy yolo11n.onnx to the Pi; set the `yolo_model` parameter to it.
  The stock COCO model knows "traffic light" (id 9) and "stop sign" (id 11).
  A model fine-tuned on traffic signs just needs new ids/names in the config.

SAFETY: traffic-light colour is a guess from pixel colours. It is always
phrased as "looks red/green" and the robot never says it is safe to cross.

Angle convention in this file: pan > 0 = left, tilt > 0 = up (degrees).
`pan_sign` / `tilt_sign` flip this if the real gimbal turns the other way.
"""
import math
import time
from collections import deque

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from guide_dog_interfaces.msg import HandleState
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Empty, String

from .vision import (YoloDetector, ocr_lines, sharpness, similar,
                     traffic_light_color, vote_lines)


# ---------------------------------------------------------------- node
class SignReader(Node):

    def __init__(self):
        super().__init__('sign_reader')
        params = {
            'image_topic': '/image_raw',
            'rate': 4.0,                     # Hz, main loop (YOLO runs once per tick)
            'camera_hfov_deg': 65.0,         # horizontal field of view, for directions
            # symbol signs (YOLO)
            'yolo_model': '',                # path to .onnx; empty = symbol signs off
            'yolo_size': 640,                # must match the export imgsz
            'yolo_class_ids': [9, 11],
            'yolo_class_names': ['traffic light', 'stop sign'],
            'yolo_confidence': 0.5,
            'vote_window': 5,
            'vote_min': 3,
            'symbol_cooldown': 30.0,         # s before the same kind of sign is repeated
            # text signs (OCR)
            'ocr_confidence': 0.7,
            'min_text_length': 3,
            'min_sharpness': 60.0,           # Laplacian variance; tune on real frames
            'burst_frames': 3,               # sharp frames OCR'd per camera position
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
            'scan_pans_deg': [40.0, 0.0, -40.0],
            'scan_tilt_deg': 15.0,
            'settle_time': 0.7,              # s to wait after moving the gimbal
        }
        for name, default in params.items():
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.hfov = g('camera_hfov_deg')
        self.class_ids = list(g('yolo_class_ids'))
        self.class_names = dict(zip(self.class_ids, g('yolo_class_names')))
        self.yolo_conf = g('yolo_confidence')
        self.vote_min = g('vote_min')
        self.votes = deque(maxlen=g('vote_window'))
        self.symbol_cooldown = g('symbol_cooldown')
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
        self.scan_pans = list(g('scan_pans_deg'))
        self.scan_tilt = g('scan_tilt_deg')
        self.settle_time = g('settle_time')

        self.bridge = CvBridge()
        self.ocr = self._load_ocr()
        self.yolo = self._load_yolo(g('yolo_model'), g('yolo_size'))

        self.frame_msg = None      # latest Image, written by the camera thread
        self.frame_count = 0
        self.pan, self.tilt = 0.0, 0.0
        self.job = None            # running read-signs generator, if any
        self.last_said = {}        # key -> time.monotonic() it was spoken
        self.last_motion = time.monotonic()
        self.auto_done = False
        self.prev_read_button = False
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
        self.create_timer(1.0 / g('rate'), self.tick)

        self.get_logger().info(
            f'Camera {g("image_topic")}, symbols {"on" if self.yolo else "off"}, '
            f'OCR {"on" if self.ocr else "off"}, gimbal {"on" if self.gimbal_on else "off"}')

    def _load_ocr(self):
        try:
            from rapidocr_onnxruntime import RapidOCR
            return RapidOCR()
        except ImportError:
            self.get_logger().error('pip install rapidocr_onnxruntime  (text reading is off)')
            return None

    def _load_yolo(self, path, size):
        if not path:
            self.get_logger().warn('No yolo_model set: symbol sign detection is off')
            return None
        try:
            return YoloDetector(path, size)
        except Exception as e:  # noqa: BLE001  (missing onnxruntime, bad file, ...)
            self.get_logger().error(f'Could not load YOLO model {path}: {e}')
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

        if self.yolo is not None:
            self.detect_symbols()

    # ------------------------------------------------------------ symbol signs
    def detect_symbols(self):
        frame = self.latest_frame()
        if frame is None:
            return
        width = frame.shape[1]

        seen = {}  # name -> (confidence, bearing, colour)
        for cid, conf, box in self.yolo(frame, self.class_ids, self.yolo_conf):
            name = self.class_names[cid]
            if name in seen and seen[name][0] >= conf:
                continue
            color = None
            if name == 'traffic light':
                x1, y1, x2, y2 = box
                color = traffic_light_color(frame[y1:y2, x1:x2])
            seen[name] = (conf, self.bearing(box, width), color)
        self.votes.append(seen)

        for name, (_, bearing, color) in seen.items():
            if sum(name in v for v in self.votes) < self.vote_min:
                continue
            where = self.where(bearing)
            if name == 'traffic light':
                look = f'It looks {color}.' if color else 'I cannot tell its colour.'
                text = f'Traffic light {where}. {look} Please check before crossing.'
            else:
                text = f'{name.capitalize()} {where}.'
            self.say_once(('symbol', name), text, self.symbol_cooldown)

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

    def read_job(self, auto):
        """Generator: each tick() runs it one step, so nothing blocks for long."""
        pans = self.scan_pans if self.gimbal_on else [0.0]
        announced = []
        for pan in pans:
            self.point(pan, self.scan_tilt if self.gimbal_on else self.tilt)
            t0 = time.monotonic()
            while time.monotonic() - t0 < self.settle_time:
                yield

            frames_lines = []
            seen_count = self.frame_count
            t0 = time.monotonic()
            while len(frames_lines) < self.burst and time.monotonic() - t0 < 5.0:
                yield
                if self.frame_count == seen_count:
                    continue  # no new frame yet
                seen_count = self.frame_count
                frame = self.latest_frame()
                if sharpness(frame) >= self.min_sharp:
                    frames_lines.append(self.ocr_lines(frame))

            lines = [t for t in vote_lines(frames_lines)
                     if not any(similar(t, a) for a in announced)]  # overlap between views
            if not lines:
                continue
            announced += lines
            text = '. '.join(lines)
            where = self.where(pan) if self.gimbal_on else None
            sentence = f'{where.capitalize()}: {text}.' if where else f'Sign says: {text}.'
            if auto:
                self.say_once(('text', text.lower()), sentence, self.text_cooldown)
            else:
                self.say(sentence)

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
