#!/usr/bin/env python3
"""
robot_interface_sim.py
Simulates wheel motion. Subscribes /wheel_commands, publishes /joint_states.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from rover_control.mavlink_codec import CommandWatchdog

JOINT_NAMES = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
]

class RobotInterfaceSim(Node):

    def __init__(self):
        super().__init__("robot_interface_sim")

        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("cmd_timeout", 0.5)   # s, same safety stop as hardware
        self.publish_rate     = self.get_parameter("publish_rate").value
        self.watchdog         = CommandWatchdog(self.get_parameter("cmd_timeout").value)
        self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]
        self.wheel_positions  = [0.0, 0.0, 0.0, 0.0]
        self.last_time        = None

        self.subscriber = self.create_subscription(
            Float64MultiArray, "/wheel_commands",
            self.wheel_commands_callback, 10)

        self.publisher = self.create_publisher(JointState, "/joint_states", 10)

        self.timer = self.create_timer(
            1.0 / self.publish_rate, self.publish_joint_states)

        self.get_logger().info("RobotInterfaceSim ready")

    def wheel_commands_callback(self, msg: Float64MultiArray):
        if len(msg.data) == 4:
            self.wheel_velocities = list(msg.data)
            self.watchdog.feed(self.get_clock().now().nanoseconds * 1e-9)

    def publish_joint_states(self):
        now = self.get_clock().now()

        if self.watchdog.tripped(now.nanoseconds * 1e-9):
            self.get_logger().warn("No /wheel_commands — stopping wheels")
            self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]

        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        dt = max(0.0, min(dt, 0.05))  # clamp: ignore spikes > 50ms
        self.last_time = now

        for i in range(4):
            self.wheel_positions[i] += self.wheel_velocities[i] * dt

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name         = JOINT_NAMES
        msg.position     = list(self.wheel_positions)
        msg.velocity     = list(self.wheel_velocities)
        msg.effort       = [0.0, 0.0, 0.0, 0.0]
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotInterfaceSim()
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