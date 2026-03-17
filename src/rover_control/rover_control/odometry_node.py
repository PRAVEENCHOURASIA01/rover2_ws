#!/usr/bin/env python3
"""
odometry_node.py
Publishes /odom and TF: odom -> base_footprint
Uses node clock for TF timestamps to avoid jitter from joint_state stamps.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdometryNode(Node):

    def __init__(self):
        super().__init__("odometry_node")

        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("track_width",  0.34)

        self.wheel_radius = self.get_parameter("wheel_radius").value
        self.track_width  = self.get_parameter("track_width").value

        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0

        self.prev_left_pos  = None
        self.prev_right_pos = None

        self.tf_broadcaster = TransformBroadcaster(self)

        self.subscriber = self.create_subscription(
            JointState, "/joint_states",
            self.joint_states_callback, 10)

        self.odom_publisher = self.create_publisher(Odometry, "/odom", 10)

        self.get_logger().info("OdometryNode ready")

    def joint_states_callback(self, msg: JointState):
        try:
            fl_idx = msg.name.index("front_left_wheel_joint")
            fr_idx = msg.name.index("front_right_wheel_joint")
        except ValueError:
            self.get_logger().warn("Joint names not found", throttle_duration_sec=5.0)
            return

        left_pos  = msg.position[fl_idx]
        right_pos = msg.position[fr_idx]

        if self.prev_left_pos is None:
            self.prev_left_pos  = left_pos
            self.prev_right_pos = right_pos
            return

        d_left  = (left_pos  - self.prev_left_pos)  * self.wheel_radius
        d_right = (right_pos - self.prev_right_pos) * self.wheel_radius

        self.prev_left_pos  = left_pos
        self.prev_right_pos = right_pos

        # Clamp to ignore impossible jumps (startup artifact)
        if abs(d_left) > 0.5 or abs(d_right) > 0.5:
            return

        d_center = (d_left + d_right) / 2.0
        d_theta  = (d_right - d_left) / self.track_width

        self.theta += d_theta
        self.x     += d_center * math.cos(self.theta)
        self.y     += d_center * math.sin(self.theta)

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # Use node clock for stable TF timestamps
        now = self.get_clock().now().to_msg()

        # TF: odom -> base_footprint
        tf_msg = TransformStamped()
        tf_msg.header.stamp            = now
        tf_msg.header.frame_id         = "odom"
        tf_msg.child_frame_id          = "base_footprint"
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x    = 0.0
        tf_msg.transform.rotation.y    = 0.0
        tf_msg.transform.rotation.z    = qz
        tf_msg.transform.rotation.w    = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # /odom topic
        odom = Odometry()
        odom.header.stamp            = now
        odom.header.frame_id         = "odom"
        odom.child_frame_id          = "base_footprint"
        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.position.z    = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        if len(msg.velocity) > max(fl_idx, fr_idx):
            v_left  = msg.velocity[fl_idx]  * self.wheel_radius
            v_right = msg.velocity[fr_idx]  * self.wheel_radius
            odom.twist.twist.linear.x  = (v_left + v_right) / 2.0
            odom.twist.twist.angular.z = (v_right - v_left) / self.track_width

        self.odom_publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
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