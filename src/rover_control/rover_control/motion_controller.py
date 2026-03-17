#!/usr/bin/env python3
"""
motion_controller.py
Converts /cmd_vel (Twist) into /wheel_commands (Float64MultiArray).
Implements differential drive kinematics.

Wheel order: [front_left, front_right, rear_left, rear_right]

Differential drive equations:
  v_left  = (linear - angular * track_width / 2) / wheel_radius
  v_right = (linear + angular * track_width / 2) / wheel_radius
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class MotionController(Node):

    def __init__(self):
        super().__init__("motion_controller")

        # Robot physical parameters
        self.declare_parameter("wheel_radius",  0.05)   # metres
        self.declare_parameter("track_width",   0.34)   # metres (centre-to-centre)

        self.wheel_radius = self.get_parameter("wheel_radius").value
        self.track_width  = self.get_parameter("track_width").value

        self.subscriber = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_vel_callback,
            10,
        )

        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/wheel_commands",
            10,
        )

        self.get_logger().info(
            f"MotionController ready — "            f"wheel_radius={self.wheel_radius}m  "            f"track_width={self.track_width}m"
        )

    def cmd_vel_callback(self, msg: Twist):
        linear  = msg.linear.x
        angular = msg.angular.z

        # Differential drive inverse kinematics
        v_left  = (linear - angular * self.track_width / 2.0) / self.wheel_radius
        v_right = (linear + angular * self.track_width / 2.0) / self.wheel_radius

        # 4-wheel drive: front and rear share the same command per side
        wheel_commands = Float64MultiArray()
        wheel_commands.data = [
            v_left,   # front_left
            v_right,  # front_right
            v_left,   # rear_left
            v_right,  # rear_right
        ]

        self.publisher.publish(wheel_commands)

        self.get_logger().debug(
            f"cmd_vel → linear={linear:+.2f} angular={angular:+.2f} | "            f"v_left={v_left:+.3f} v_right={v_right:+.3f} rad/s"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()