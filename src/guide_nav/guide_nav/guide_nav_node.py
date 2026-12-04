"""guide_nav: named places -> Nav2 NavigateToPose goals.

Subscribes:
  /guide/goto    (std_msgs/String)  place name, e.g. "kitchen"
  /guide/cancel  (std_msgs/Empty)   stop the current trip
Publishes:
  /speech        (std_msgs/String)  progress announcements -> speaker
Action client:
  navigate_to_pose (nav2_msgs/NavigateToPose) -> Nav2

Places live in config/places.yaml (map-frame x, y in metres, yaw in degrees).
Record them by driving the robot to a spot and reading /amcl_pose.
"""
import math

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Empty, String


class GuideNav(Node):

    def __init__(self):
        super().__init__('guide_nav')
        self.declare_parameter('places_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('almost_there_distance', 3.0)  # m

        self.map_frame = self.get_parameter('map_frame').value
        self.almost_there = self.get_parameter('almost_there_distance').value
        self.places = self._load_places(self.get_parameter('places_file').value)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None
        self.destination = None
        self.said_almost = False

        self.speech_pub = self.create_publisher(String, '/speech', 10)
        self.create_subscription(String, '/guide/goto', self.on_goto, 10)
        self.create_subscription(Empty, '/guide/cancel', self.on_cancel, 10)
        self.get_logger().info(f'Known places: {", ".join(self.places) or "none"}')

    # ---------- helpers ----------
    def _load_places(self, path):
        if not path:
            self.get_logger().warn('No places_file set')
            return {}
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        return {name.lower(): p for name, p in (data.get('places') or {}).items()}

    def say(self, text):
        self.speech_pub.publish(String(data=text))

    def _pose(self, place):
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(place['x'])
        pose.pose.position.y = float(place['y'])
        yaw = math.radians(float(place.get('yaw', 0.0)))
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    # ---------- commands ----------
    def on_goto(self, msg: String):
        name = msg.data.strip().lower()
        if name not in self.places:
            self.say(f'I do not know {name}. I know: {", ".join(self.places)}.')
            return
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self.say('Navigation is not ready yet.')
            return

        self._cancel_current()
        self.destination = name
        self.said_almost = False
        goal = NavigateToPose.Goal(pose=self._pose(self.places[name]))
        self.say(f'Going to {name}.')
        future = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(lambda f: self.on_goal_response(f, name))

    def on_cancel(self, _msg):
        if self.goal_handle is not None:
            self._cancel_current()
            self.say('Stopped.')

    def _cancel_current(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    # ---------- action callbacks ----------
    def on_goal_response(self, future, name):
        handle = future.result()
        if not handle.accepted:
            self.say(f'I cannot plan a route to {name}.')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(f, handle, name))

    def on_feedback(self, feedback_msg):
        remaining = feedback_msg.feedback.distance_remaining
        if 0.0 < remaining < self.almost_there and not self.said_almost:
            self.said_almost = True
            self.say('Almost there.')

    def on_result(self, future, handle, name):
        if handle is not self.goal_handle:
            return  # an older goal we replaced or cancelled: stay quiet
        self.goal_handle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.say(f'We have arrived at {name}.')
        elif status == GoalStatus.STATUS_CANCELED:
            self.say('Trip cancelled.')
        else:
            self.say(f'I could not reach {name}.')


def main(args=None):
    rclpy.init(args=args)
    node = GuideNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
