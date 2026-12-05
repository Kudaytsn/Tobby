"""camera_node: publishes the pan-tilt USB camera on /image_raw.

Same camera settings as tools/sign_test.py (V4L2, MJPG, 1280x720), which we
measured at 30 fps on the Pi. Used instead of usb_cam so the resolution and
format are exactly what we tested.

Publishes only `publish_rate` frames per second (default 10): sign_reader
looks at ~2 per second, and every 1280x720 frame is 2.7 MB to pass around.
A reader thread grabs every frame (so the newest one is always ready) but
only decodes the JPEG as often as we publish: decoding all 30 frames/s of
1280x720 cost a whole CPU core.
"""
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera')
        self.declare_parameter('device', 0)            # /dev/video0
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('fps', 30)
        self.declare_parameter('publish_rate', 10.0)   # Hz on /image_raw
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('topic', '/image_raw')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.frame_id = g('frame_id')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, g('topic'), qos_profile_sensor_data)

        self.cap = cv2.VideoCapture(int(g('device')), cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open /dev/video{g("device")}: busy? '
                               f'(sudo fuser -v /dev/video{g("device")})')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, g('width'))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, g('height'))
        self.cap.set(cv2.CAP_PROP_FPS, g('fps'))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(f'camera {w}x{h}, publishing {g("publish_rate")} Hz on {g("topic")}')

        self.lock = threading.Lock()
        self.frame, self.stamp, self.sent = None, None, None
        self.running = True
        threading.Thread(target=self.reader, daemon=True).start()
        self.create_timer(1.0 / g('publish_rate'), self.publish)

    def reader(self):
        # grab() takes every frame off the camera (cheap, keeps it fresh);
        # retrieve() = JPEG decode (expensive) only as often as we publish.
        fails, last_decode = 0, 0.0
        period = 1.0 / self.get_parameter('publish_rate').value
        while self.running:
            if not self.cap.grab():
                fails += 1
                if fails % 30 == 1:
                    self.get_logger().warn('camera read failed')
                time.sleep(0.05)
                continue
            fails = 0
            now = time.monotonic()
            if now - last_decode < period * 0.9:
                continue
            ok, frame = self.cap.retrieve()
            if ok:
                last_decode = now
                with self.lock:
                    self.frame, self.stamp = frame, self.get_clock().now()

    def publish(self):
        with self.lock:
            frame, stamp = self.frame, self.stamp
        if frame is None or stamp is self.sent:
            return
        self.sent = stamp
        msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

    def destroy_node(self):
        self.running = False
        self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
