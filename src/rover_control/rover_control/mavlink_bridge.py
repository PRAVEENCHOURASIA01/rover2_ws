#!/usr/bin/env python3
"""
mavlink_bridge.py
Bridges the rover's ROS 2 graph to a MAVLink ground station (e.g. QGroundControl).

ROS -> MAVLink (UDP, default udpout:127.0.0.1:14550)
  HEARTBEAT            1 Hz   MAV_TYPE_GROUND_ROVER
  ATTITUDE             telemetry_rate   from /odom orientation
  LOCAL_POSITION_NED   telemetry_rate   from /odom pose + twist (ENU -> NED)
  VFR_HUD              telemetry_rate   groundspeed, heading, throttle
  STATUSTEXT           on events (GCS link up/lost, failsafe)

MAVLink -> ROS
  MANUAL_CONTROL  -> /cmd_vel (Twist), when enable_manual_control is true
  GCS HEARTBEAT   -> link monitor; if the GCS was driving and goes silent
                     for gcs_timeout seconds, a zero Twist is sent (failsafe)
"""

import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from rover_control.mavlink_codec import (
    quat_to_euler, enu_to_ned_position, enu_to_ned_attitude,
    body_velocity_to_ned, heading_deg, manual_control_to_twist, LinkMonitor,
)

try:
    from pymavlink import mavutil
except ImportError:  # reported in __init__ so the error is readable
    mavutil = None


class MavlinkBridge(Node):

    def __init__(self):
        super().__init__("mavlink_bridge")

        self.declare_parameter("gcs_url", "udpout:127.0.0.1:14550")
        self.declare_parameter("system_id", 1)
        self.declare_parameter("component_id", 1)
        self.declare_parameter("telemetry_rate", 10.0)      # Hz
        self.declare_parameter("enable_manual_control", True)
        self.declare_parameter("max_linear", 0.3)            # m/s at full stick
        self.declare_parameter("max_angular", 1.0)           # rad/s at full stick
        self.declare_parameter("gcs_timeout", 1.5)           # s
        self.declare_parameter("max_rpm", 200.0)             # for throttle %
        self.declare_parameter("wheel_radius", 0.05)

        p = lambda n: self.get_parameter(n).value
        self.max_linear = p("max_linear")
        self.max_angular = p("max_angular")
        self.manual_enabled = p("enable_manual_control")
        self.max_speed = p("max_rpm") * 2.0 * 3.14159265 / 60.0 * p("wheel_radius")

        if mavutil is None:
            raise RuntimeError("pymavlink is not installed: pip install pymavlink")

        self.mav_conn = mavutil.mavlink_connection(
            p("gcs_url"),
            source_system=int(p("system_id")),
            source_component=int(p("component_id")),
        )
        self.mav = self.mav_conn.mav
        self.mavlink = mavutil.mavlink

        self.boot = time.monotonic()
        self.odom = None
        self.gcs = LinkMonitor(p("gcs_timeout"))
        self.gcs_driving = False

        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.create_timer(1.0, self.send_heartbeat)
        self.create_timer(1.0 / p("telemetry_rate"), self.send_telemetry)
        self.create_timer(0.02, self.poll)   # 50 Hz receive loop

        self.get_logger().info(f"MavlinkBridge ready — streaming to {p('gcs_url')}")

    # ── helpers ────────────────────────────────────────────────
    def boot_ms(self):
        return int((time.monotonic() - self.boot) * 1000) & 0xFFFFFFFF

    def statustext(self, severity, text):
        self.get_logger().info(f"STATUSTEXT: {text}")
        self.mav.statustext_send(severity, text.encode()[:50])

    # ── ROS -> MAVLink ─────────────────────────────────────────
    def odom_cb(self, msg: Odometry):
        self.odom = msg

    def send_heartbeat(self):
        m = self.mavlink
        base_mode = m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.gcs_driving:
            base_mode |= m.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED | m.MAV_MODE_FLAG_SAFETY_ARMED
        self.mav.heartbeat_send(
            m.MAV_TYPE_GROUND_ROVER, m.MAV_AUTOPILOT_GENERIC,
            base_mode, 0, m.MAV_STATE_ACTIVE)

    def send_telemetry(self):
        if self.odom is None:
            return
        pose = self.odom.pose.pose
        tw = self.odom.twist.twist
        q = pose.orientation

        roll, pitch, yaw_enu = quat_to_euler(q.x, q.y, q.z, q.w)
        r, p, y = enu_to_ned_attitude(roll, pitch, yaw_enu)
        north, east, down = enu_to_ned_position(
            pose.position.x, pose.position.y, pose.position.z)
        vn, ve, vd = body_velocity_to_ned(tw.linear.x, tw.linear.y, yaw_enu)
        t = self.boot_ms()

        # body rates: FLU -> FRD flips y and z
        self.mav.attitude_send(t, r, p, y, tw.angular.x, -tw.angular.y, -tw.angular.z)
        self.mav.local_position_ned_send(t, north, east, down, vn, ve, vd)

        speed = abs(tw.linear.x)
        throttle = int(min(100, round(speed / self.max_speed * 100))) if self.max_speed > 0 else 0
        self.mav.vfr_hud_send(speed, speed, heading_deg(y), throttle, -down, -vd)

    # ── MAVLink -> ROS ─────────────────────────────────────────
    def poll(self):
        while True:
            msg = self.mav_conn.recv_match(blocking=False)
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "HEARTBEAT" and msg.type == self.mavlink.MAV_TYPE_GCS:
                self.gcs.seen(time.monotonic())
            elif kind == "MANUAL_CONTROL" and self.manual_enabled:
                self.gcs.seen(time.monotonic())
                lin, ang = manual_control_to_twist(
                    msg.x, msg.r, self.max_linear, self.max_angular)
                self.publish_cmd(lin, ang)
                self.gcs_driving = True

        change = self.gcs.update(time.monotonic())
        if change == "connected":
            self.statustext(self.mavlink.MAV_SEVERITY_INFO, "GCS link up")
        elif change == "lost":
            self.get_logger().warn("GCS link lost")
            if self.gcs_driving:
                self.publish_cmd(0.0, 0.0)
                self.gcs_driving = False
                self.statustext(self.mavlink.MAV_SEVERITY_WARNING,
                                "Failsafe: GCS lost, rover stopped")

    def publish_cmd(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
