#!/usr/bin/env python3
import sys
import tty
import termios
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

LINEAR_SPEED  = 0.3
ANGULAR_SPEED = 1.0

KEY_BINDINGS = {
    "w": ( LINEAR_SPEED,  0.0),
    "s": (-LINEAR_SPEED,  0.0),
    "a": ( 0.0,  ANGULAR_SPEED),
    "d": ( 0.0, -ANGULAR_SPEED),
    " ": ( 0.0,  0.0),
}

MSG = """
Controls: W=Forward  S=Backward  A=Left  D=Right  SPACE=Stop  Q=Quit
"""

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def send(self, linear, angular):
        msg = Twist()
        msg.linear.x  = linear
        msg.angular.z = angular
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()

    settings = termios.tcgetattr(sys.stdin)
    print(MSG)

    try:
        while rclpy.ok():
            tty.setraw(sys.stdin.fileno())
            key = sys.stdin.read(1)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

            key = key.lower()

            if key == "q" or key == "":
                break

            if key in KEY_BINDINGS:
                linear, angular = KEY_BINDINGS[key]
                node.send(linear, angular)
                print(f"linear={linear:+.1f}  angular={angular:+.1f}")

    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        # send stop before shutdown
        msg = Twist()
        node.pub.publish(msg)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()