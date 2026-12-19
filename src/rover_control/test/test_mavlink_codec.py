"""Unit tests for the ROS-free MAVLink helpers. Run with: python3 -m pytest src/rover_control/test"""

import math

import pytest

from rover_control.mavlink_codec import (
    wrap_pi, quat_to_euler, enu_to_ned_position, enu_to_ned_attitude,
    body_velocity_to_ned, heading_deg, manual_control_to_twist,
    LinkMonitor, CommandWatchdog,
)


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


@pytest.mark.parametrize("yaw", [0.0, 0.7, -2.5, math.pi / 2])
def test_quat_to_euler_yaw_only(yaw):
    r, p, y = quat_to_euler(*yaw_quat(yaw))
    assert r == pytest.approx(0.0, abs=1e-9)
    assert p == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(yaw)


def test_wrap_pi():
    assert wrap_pi(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap_pi(-3 * math.pi / 2) == pytest.approx(math.pi / 2)


def test_position_enu_to_ned():
    # 2 m east, 3 m north, 1 m up  ->  3 m north, 2 m east, -1 m down
    assert enu_to_ned_position(2.0, 3.0, 1.0) == (3.0, 2.0, -1.0)


@pytest.mark.parametrize("yaw_enu, heading", [
    (0.0, 90),            # facing east
    (math.pi / 2, 0),     # facing north
    (math.pi, 270),       # facing west
    (-math.pi / 2, 180),  # facing south
])
def test_heading_conversion(yaw_enu, heading):
    _, _, yaw_ned = enu_to_ned_attitude(0.0, 0.0, yaw_enu)
    assert heading_deg(yaw_ned) == heading


def test_nose_up_pitch_keeps_meaning():
    # ROS FLU: nose up is negative pitch about +y (left). MAVLink FRD: nose up is positive.
    _, p, _ = enu_to_ned_attitude(0.0, -0.2, 0.0)
    assert p == pytest.approx(0.2)


def test_forward_velocity_facing_north_is_north():
    vn, ve, vd = body_velocity_to_ned(1.0, 0.0, math.pi / 2)
    assert (vn, ve, vd) == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)


def test_forward_velocity_facing_east_is_east():
    vn, ve, _ = body_velocity_to_ned(1.0, 0.0, 0.0)
    assert (vn, ve) == pytest.approx((0.0, 1.0), abs=1e-9)


def test_manual_control_full_stick():
    lin, ang = manual_control_to_twist(1000, 0, 0.3, 1.0)
    assert lin == pytest.approx(0.3) and ang == 0.0


def test_manual_control_yaw_right_is_negative_angular_z():
    _, ang = manual_control_to_twist(0, 1000, 0.3, 1.0)
    assert ang == pytest.approx(-1.0)


def test_manual_control_deadband_and_clamp():
    assert manual_control_to_twist(30, -40, 0.3, 1.0) == (0.0, 0.0)
    lin, _ = manual_control_to_twist(5000, 0, 0.3, 1.0)
    assert lin == pytest.approx(0.3)


def test_link_monitor_edges():
    m = LinkMonitor(timeout_s=1.0)
    assert m.update(0.0) is None          # never seen
    m.seen(0.0)
    assert m.update(0.1) == "connected"
    assert m.update(0.9) is None
    assert m.update(1.2) == "lost"
    assert m.update(5.0) is None          # reported once


def test_watchdog_trips_once_and_rearms():
    w = CommandWatchdog(timeout_s=0.5)
    assert not w.tripped(10.0)            # no command yet: nothing to stop
    w.feed(10.0)
    assert not w.tripped(10.4)
    assert w.tripped(10.6)
    assert not w.tripped(10.7)            # one-shot
    assert w.expired(10.7)
    w.feed(11.0)
    assert not w.expired(11.1)
    assert w.tripped(11.6)
