#!/usr/bin/env python3
"""
robot_interface_hw.py
Hardware interface for 4-wheel differential drive rover.
L298N motor driver controlled via Raspberry Pi GPIO.

Wiring (BCM numbering):
  IN1=17  IN2=27  ENA=18   <- Left motors
  IN3=22  IN4=23  ENB=24   <- Right motors

Drop-in replacement for robot_interface_sim.py.
Subscribe /wheel_commands -> drive real motors.
Publish   /joint_states   -> estimated from velocity (no encoders).

Safety: if no /wheel_commands arrive for cmd_timeout seconds (planner or
teleop crashed, link dropped), the motors are stopped until commands resume.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from rover_control.mavlink_codec import CommandWatchdog

# GPIO available only on real hardware
try:
    import RPi.GPIO as GPIO
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False

# ── GPIO pin assignments (BCM) ──────────────────────────────────
IN1 = 17   # Left  forward
IN2 = 27   # Left  backward
ENA = 18   # Left  PWM

IN3 = 22   # Right forward
IN4 = 23   # Right backward
ENB = 24   # Right PWM

PWM_FREQ = 1000   # Hz

JOINT_NAMES = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
]


class RobotInterfaceHW(Node):

    def __init__(self):
        super().__init__("robot_interface_hw")

        self.declare_parameter("wheel_radius",  0.05)
        self.declare_parameter("max_rpm",       200.0)   # tune for your motors
        self.declare_parameter("publish_rate",  100.0)
        self.declare_parameter("cmd_timeout",   0.5)     # s, stop motors after this

        self.wheel_radius = self.get_parameter("wheel_radius").value
        self.max_rpm      = self.get_parameter("max_rpm").value
        self.publish_rate = self.get_parameter("publish_rate").value
        self.watchdog     = CommandWatchdog(self.get_parameter("cmd_timeout").value)

        # max angular velocity [rad/s] at 100% PWM
        self.max_rad_s = self.max_rpm * 2.0 * 3.14159 / 60.0

        self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]
        self.wheel_positions  = [0.0, 0.0, 0.0, 0.0]
        self.last_time        = None

        self._setup_gpio()

        self.subscriber = self.create_subscription(
            Float64MultiArray, "/wheel_commands",
            self.wheel_commands_callback, 10)

        self.publisher = self.create_publisher(
            JointState, "/joint_states", 10)

        self.timer = self.create_timer(
            1.0 / self.publish_rate, self.update)

        self.get_logger().info("RobotInterfaceHW ready — driving real motors")

    # ── GPIO setup ─────────────────────────────────────────────
    def _setup_gpio(self):
        if not GPIO_AVAILABLE:
            self.get_logger().warn("RPi.GPIO not available — motor output disabled")
            self.pwm_left  = None
            self.pwm_right = None
            return

        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        for pin in [IN1, IN2, ENA, IN3, IN4, ENB]:
            GPIO.setup(pin, GPIO.OUT)
            GPIO.output(pin, GPIO.LOW)

        self.pwm_left  = GPIO.PWM(ENA, PWM_FREQ)
        self.pwm_right = GPIO.PWM(ENB, PWM_FREQ)
        self.pwm_left.start(0)
        self.pwm_right.start(0)

    # ── Convert rad/s -> direction + PWM duty cycle ─────────────
    def _set_motor(self, velocity_rad_s, in_fwd, in_bwd, pwm):
        """
        velocity_rad_s : signed wheel velocity
        Positive = forward, Negative = backward
        """
        duty = min(abs(velocity_rad_s) / self.max_rad_s * 100.0, 100.0)

        if pwm is None:
            return

        if velocity_rad_s > 0.05:
            GPIO.output(in_fwd, GPIO.HIGH)
            GPIO.output(in_bwd, GPIO.LOW)
            pwm.ChangeDutyCycle(duty)
        elif velocity_rad_s < -0.05:
            GPIO.output(in_fwd, GPIO.LOW)
            GPIO.output(in_bwd, GPIO.HIGH)
            pwm.ChangeDutyCycle(duty)
        else:
            # Stop — brake
            GPIO.output(in_fwd, GPIO.LOW)
            GPIO.output(in_bwd, GPIO.LOW)
            pwm.ChangeDutyCycle(0)

    # ── Subscriber callback ─────────────────────────────────────
    def wheel_commands_callback(self, msg: Float64MultiArray):
        """
        wheel_commands order: [FL, FR, RL, RR]
        Left  = average of FL and RL
        Right = average of FR and RR
        """
        if len(msg.data) != 4:
            return

        self.watchdog.feed(self._now_s())
        self.wheel_velocities = list(msg.data)

        v_left  = (msg.data[0] + msg.data[2]) / 2.0   # FL + RL average
        v_right = (msg.data[1] + msg.data[3]) / 2.0   # FR + RR average

        self._set_motor(v_left,  IN1, IN2, self.pwm_left)
        self._set_motor(v_right, IN3, IN4, self.pwm_right)

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ── Timer: publish estimated joint states ───────────────────
    def update(self):
        now = self.get_clock().now()

        if self.watchdog.tripped(now.nanoseconds * 1e-9):
            self.get_logger().warn(
                "No /wheel_commands for "
                f"{self.watchdog.timeout_s:.2f}s — stopping motors")
            self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]
            self._set_motor(0.0, IN1, IN2, self.pwm_left)
            self._set_motor(0.0, IN3, IN4, self.pwm_right)

        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        dt = max(0.0, min(dt, 0.05))
        self.last_time = now

        # Integrate velocity -> position (dead reckoning, no encoders)
        for i in range(4):
            self.wheel_positions[i] += self.wheel_velocities[i] * dt

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name         = JOINT_NAMES
        msg.position     = list(self.wheel_positions)
        msg.velocity     = list(self.wheel_velocities)
        msg.effort       = [0.0, 0.0, 0.0, 0.0]
        self.publisher.publish(msg)

    # ── Cleanup ─────────────────────────────────────────────────
    def destroy_node(self):
        if GPIO_AVAILABLE and self.pwm_left:
            self.pwm_left.stop()
            self.pwm_right.stop()
            GPIO.cleanup()
            self.get_logger().info("GPIO cleaned up")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotInterfaceHW()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()