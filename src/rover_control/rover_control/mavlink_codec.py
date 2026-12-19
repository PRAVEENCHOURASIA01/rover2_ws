"""
mavlink_codec.py
Pure-Python helpers for the MAVLink bridge. No ROS imports, so they can be
unit-tested anywhere.

Frame conventions
  ROS (REP 103):  world ENU (x east, y north, z up), body FLU
  MAVLink:        world NED (x north, y east, z down), body FRD
"""

import math


def wrap_pi(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_euler(x, y, z, w):
    """Quaternion -> (roll, pitch, yaw) in radians, ZYX order."""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def enu_to_ned_position(x, y, z):
    """ENU position -> NED position."""
    return y, x, -z


def enu_to_ned_attitude(roll, pitch, yaw):
    """
    ROS attitude (FLU body in ENU world) -> MAVLink attitude (FRD body in NED
    world). Yaw 0 points east in ROS and north in MAVLink, and turns the other
    way, so yaw_ned = pi/2 - yaw_enu.
    """
    return roll, -pitch, wrap_pi(math.pi / 2.0 - yaw)


def body_velocity_to_ned(v_forward, v_left, yaw_enu):
    """Body-frame (FLU) planar velocity + ENU yaw -> NED world velocity."""
    ve = v_forward * math.cos(yaw_enu) - v_left * math.sin(yaw_enu)
    vn = v_forward * math.sin(yaw_enu) + v_left * math.cos(yaw_enu)
    return vn, ve, 0.0


def heading_deg(yaw_ned):
    """NED yaw (rad) -> compass heading 0..359 deg, as VFR_HUD expects."""
    return int(round(math.degrees(yaw_ned))) % 360


def manual_control_to_twist(x, r, max_linear, max_angular, deadband=50):
    """
    MAVLink MANUAL_CONTROL axes (-1000..1000) -> (linear m/s, angular rad/s).
      x: forward stick, positive = forward
      r: yaw stick, positive = turn right (clockwise seen from above)
    ROS angular.z is positive counter-clockwise, hence the sign flip on r.
    """
    def axis(v):
        v = max(-1000, min(1000, int(v)))
        if abs(v) < deadband:
            return 0.0
        # rescale so output starts at 0 just outside the deadband
        sign = 1.0 if v > 0 else -1.0
        return sign * (abs(v) - deadband) / (1000.0 - deadband)

    return axis(x) * max_linear, -axis(r) * max_angular


class LinkMonitor:
    """
    Tracks whether a peer (GCS) is alive from the times its messages arrive.
    update() reports a change of state once, so callers can log the edge.
    """

    def __init__(self, timeout_s):
        self.timeout_s = timeout_s
        self.last_seen = None
        self.alive = False

    def seen(self, now_s):
        self.last_seen = now_s

    def update(self, now_s):
        """Return 'connected', 'lost' or None (no change)."""
        alive = self.last_seen is not None and now_s - self.last_seen <= self.timeout_s
        if alive != self.alive:
            self.alive = alive
            return "connected" if alive else "lost"
        return None


class CommandWatchdog:
    """
    Stops a drive when commands stop arriving.
    feed() on every command; expired() is True while the last command is
    older than timeout_s, and tripped() is True only on the first check
    after it expires (for one-shot logging / stopping).
    """

    def __init__(self, timeout_s):
        self.timeout_s = timeout_s
        self.last_cmd = None
        self._tripped = False

    def feed(self, now_s):
        self.last_cmd = now_s
        self._tripped = False

    def expired(self, now_s):
        return self.last_cmd is not None and now_s - self.last_cmd > self.timeout_s

    def tripped(self, now_s):
        if self.expired(now_s) and not self._tripped:
            self._tripped = True
            return True
        return False
