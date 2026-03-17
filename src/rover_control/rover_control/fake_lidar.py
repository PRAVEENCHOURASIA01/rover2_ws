#!/usr/bin/env python3
"""
fake_lidar.py
Publishes a simulated LaserScan on /scan.
Simulates a 360-degree LiDAR with configurable fake obstacles.
The scan is in the base_link frame.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class FakeLidar(Node):

    def __init__(self):
        super().__init__("fake_lidar")

        self.declare_parameter("scan_rate",   10.0)    # Hz
        self.declare_parameter("range_min",   0.12)    # m
        self.declare_parameter("range_max",   8.0)     # m
        self.declare_parameter("num_samples", 360)

        self.scan_rate   = self.get_parameter("scan_rate").value
        self.range_min   = self.get_parameter("range_min").value
        self.range_max   = self.get_parameter("range_max").value
        self.num_samples = int(self.get_parameter("num_samples").value)

        # Fake obstacles: list of (angle_deg, distance_m)
        # These represent walls/boxes in the environment
        self.obstacles = [
            # Front wall at 2.0m
            (0,   2.0), (5,   2.05), (355, 2.05),
            (10,  2.1), (350, 2.1),
            # Left wall at 1.5m
            (85,  1.5), (90,  1.5), (95,  1.5),
            (80,  1.55), (100, 1.55),
            # Right wall at 1.5m
            (265, 1.5), (270, 1.5), (275, 1.5),
            (260, 1.55), (280, 1.55),
            # Box obstacle front-right
            (45,  1.2), (50,  1.2), (55,  1.2),
            (40,  1.25), (60,  1.25),
            # Box obstacle front-left
            (305, 1.3), (310, 1.3), (315, 1.3),
            (300, 1.35), (320, 1.35),
            # Rear wall at 2.0m
            (175, 2.0), (180, 2.0), (185, 2.0),
        ]

        self.publisher = self.create_publisher(LaserScan, "/scan", 10)
        self.timer     = self.create_timer(1.0 / self.scan_rate, self.publish_scan)

        self.get_logger().info("FakeLidar ready — publishing /scan")

    def publish_scan(self):
        now = self.get_clock().now().to_msg()

        # Build range array — default to max range (open space)
        ranges = [self.range_max] * self.num_samples

        # Paint obstacles into range array
        for angle_deg, dist in self.obstacles:
            idx = int(angle_deg % 360)
            if 0 <= idx < self.num_samples:
                ranges[idx] = min(ranges[idx], dist)

        msg = LaserScan()
        msg.header.stamp    = now
        msg.header.frame_id = "base_link"
        msg.angle_min       = -math.pi
        msg.angle_max       =  math.pi
        msg.angle_increment = 2.0 * math.pi / self.num_samples
        msg.time_increment  = 0.0
        msg.scan_time       = 1.0 / self.scan_rate
        msg.range_min       = self.range_min
        msg.range_max       = self.range_max
        msg.ranges          = ranges
        msg.intensities     = []

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeLidar()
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