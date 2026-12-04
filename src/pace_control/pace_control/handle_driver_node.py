"""handle_driver: reads the handle hardware -> /handle/state.

Buttons are wired to Pi 5 GPIO pins (to GND, internal pull-up) and read
with gpiozero (on the Pi 5 it needs the lgpio backend: pip install lgpio).
If gpiozero isn't available (e.g. on a laptop) it runs in "no hardware"
mode: all buttons released and no force sensor (grip_force = -1). That lets
the rest of the stack run, and you can then publish /handle/state by hand.

TODO: force sensor. A load cell + HX711 amplifier on two GPIO pins is the
usual choice. Fill in read_force() and return newtons.
"""
import rclpy
from guide_dog_interfaces.msg import HandleState
from rclpy.node import Node


class HandleDriver(Node):

    def __init__(self):
        super().__init__('handle_driver')
        self.declare_parameter('faster_pin', 17)  # BCM numbering
        self.declare_parameter('slower_pin', 27)
        self.declare_parameter('stop_pin', 22)
        self.declare_parameter('read_signs_pin', 23)
        self.declare_parameter('rate', 20.0)      # Hz

        self.buttons = self._setup_buttons()
        self.pub = self.create_publisher(HandleState, '/handle/state', 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.publish_state)

    def _setup_buttons(self):
        try:
            from gpiozero import Button
            return {name: Button(self.get_parameter(f'{name}_pin').value, pull_up=True)
                    for name in ('faster', 'slower', 'stop', 'read_signs')}
        except Exception as e:  # noqa: BLE001  (ImportError, no GPIO chip, ...)
            self.get_logger().warn(f'No handle hardware ({e}); publishing idle state')
            return None

    def read_force(self) -> float:
        return -1.0  # TODO: HX711 load cell, in newtons

    def publish_state(self):
        msg = HandleState()
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.buttons:
            msg.faster = self.buttons['faster'].is_pressed
            msg.slower = self.buttons['slower'].is_pressed
            msg.stop = self.buttons['stop'].is_pressed
            msg.read_signs = self.buttons['read_signs'].is_pressed
        msg.grip_force = self.read_force()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HandleDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
