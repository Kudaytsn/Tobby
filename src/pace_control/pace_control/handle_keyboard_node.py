"""handle_keyboard: a fake handle you drive from the keyboard (works over SSH).

Use instead of handle_driver until the real buttons are wired to GPIO:
    ros2 run pace_control handle_keyboard

Keys:
    +  / =   faster          -       slower
    space    stop / resume   r       read signs
    g        cycle grip: no sensor -> holding (10 N) -> let go (0 N)
    q        quit

A key press is sent as "button down" for one message, then "up", exactly
like a quick press of a real button.
"""
import select
import sys
import termios
import tty

import rclpy
from guide_dog_interfaces.msg import HandleState
from rclpy.node import Node

GRIP_STATES = [(-1.0, 'no sensor'), (10.0, 'holding'), (0.0, 'let go')]
KEYS = {'+': 'faster', '=': 'faster', '-': 'slower', ' ': 'stop', 'r': 'read_signs', 'y': 'read_signs'}


class HandleKeyboard(Node):

    def __init__(self):
        super().__init__('handle_keyboard')
        self.pub = self.create_publisher(HandleState, '/handle/state', 10)
        self.grip = 0
        print(__doc__.split('Keys:')[1])
        print(f'grip: {GRIP_STATES[self.grip][1]}')

    def publish(self, pressed=None):
        msg = HandleState()
        msg.header.stamp = self.get_clock().now().to_msg()
        if pressed:
            setattr(msg, pressed, True)
        msg.grip_force = GRIP_STATES[self.grip][0]
        self.pub.publish(msg)

    def handle_key(self, key):
        """Returns False to quit."""
        if key == 'q':
            return False
        if key == 'g':
            self.grip = (self.grip + 1) % len(GRIP_STATES)
            print(f'grip: {GRIP_STATES[self.grip][1]}\r')
        elif key in KEYS:
            print(f'{KEYS[key]}\r')
            self.publish(KEYS[key])  # button down...
        return True


def main(args=None):
    rclpy.init(args=args)
    node = HandleKeyboard()
    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            # 20 Hz like the real handle; pace_control stops if messages stop
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready and not node.handle_key(sys.stdin.read(1)):
                break
            node.publish()  # ...and up again
            rclpy.spin_once(node, timeout_sec=0)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
