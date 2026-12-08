"""Follower check, the safety layer arbiter, and leg-time logging."""

import math
from pathlib import Path
from unittest.mock import Mock
from xml.etree import ElementTree

import pytest

from conftest import PACKAGE
from reactive_tb4.behaviors import MotionCommand
from reactive_tb4.perception import FrontObstacleReport
from tour_guide_tb4.follower import nearest_follower
from tour_guide_tb4.safety import (
    build_safety_arbiter, contact_sensor_blocker, needs_bumper_backup, ReverseCommandTrace,
    SafetySnapshot)
from tour_guide_tb4.speed_log import append_leg, estimate_speed, Leg, load_legs

N = 360
INC = 2.0 * math.pi / N


def scan_with(points):
    """Build a 360-beam scan (laser frame = robot frame) from {angle_deg: range}."""
    ranges = [math.inf] * N
    for angle_deg, distance in points.items():
        ranges[int(round(angle_deg)) % N] = distance
    return ranges


def follower(ranges):
    return nearest_follower(ranges, 0.0, INC, 0.1, 12.0, 0.0)


def test_person_behind_is_seen():
    # Two legs about 1.2 m straight behind the robot (angle 180 deg).
    legs = dict.fromkeys((172, 173, 174, 175, 176, 184, 185, 186, 187, 188), 1.2)
    assert follower(scan_with(legs)) == 1.2


def test_nobody_behind():
    assert follower(scan_with({})) is None
    # Someone in FRONT does not count.
    assert follower(scan_with(dict.fromkeys(range(-3, 4), 1.0))) is None


def test_wall_behind_is_not_a_person():
    # A flat wall 1.5 m behind fills the whole rear sector.
    wall = {a: 1.5 / abs(math.cos(math.radians(a - 180))) for a in range(135, 226)}
    assert follower(scan_with(wall)) is None


def test_person_too_far_away():
    legs = dict.fromkeys(range(178, 183), 3.0)
    assert follower(scan_with(legs)) is None


def snapshot(**kw):
    front = kw.pop('front', FrontObstacleReport(math.inf, math.inf, 0.1, 0.05))
    base = {'bumper_pressed': False, 'teleop_command': None, 'front': front, 'yaw': 0.0,
            'forward_odometer': 0.0, 'nav_command': None, 'bump_count': 0, 'odometer': 0.0}
    base.update(kw)
    return SafetySnapshot(**base)


def test_safety_layer_priorities():
    arbiter = build_safety_arbiter()
    nav = MotionCommand(0.2, 0.1)
    assert arbiter.arbitrate(snapshot())[0] == 'none'
    assert arbiter.arbitrate(snapshot(nav_command=nav)) == ('nav', nav)
    key = MotionCommand(0.0, 0.5)
    assert arbiter.arbitrate(snapshot(nav_command=nav, teleop_command=key)) == ('teleop', key)
    assert arbiter.arbitrate(snapshot(nav_command=nav, teleop_command=key,
                                      bumper_pressed=True, bump_count=1))[0] == 'halt'


def test_bump_then_back_up_then_hand_back_to_nav():
    arbiter = build_safety_arbiter(backup_distance=0.15)
    nav = MotionCommand(0.2, 0.0)
    assert arbiter.arbitrate(snapshot(nav_command=nav, bumper_pressed=True,
                                      bump_count=1))[0] == 'halt'
    name, command = arbiter.arbitrate(snapshot(nav_command=nav, bump_count=1, odometer=0.0))
    assert name == 'backup' and command.linear < 0.0
    assert arbiter.arbitrate(snapshot(nav_command=nav, bump_count=1,
                                      odometer=0.10))[0] == 'backup'
    assert arbiter.arbitrate(snapshot(nav_command=nav, bump_count=1,
                                      odometer=0.16))[0] == 'nav'


def test_hardware_contact_stops_then_allows_only_filtered_straight_reverse():
    arbiter = build_safety_arbiter(base_bump_reflex=True)
    reverse = MotionCommand(-0.2, 0.0)
    contact = dict(bumper_pressed=True, bump_count=1, contact_reverse_allowed=True)
    assert arbiter.arbitrate(snapshot(nav_command=reverse, **contact))[0] == 'halt'
    for nav in (None, MotionCommand(0.2, 0.0), MotionCommand(-0.1, 0.3)):
        assert arbiter.arbitrate(snapshot(nav_command=nav, **contact))[0] == 'halt'
    assert arbiter.arbitrate(snapshot(nav_command=reverse, **contact)) == (
        'backup', MotionCommand(-0.1, 0.0))
    contact['contact_reverse_allowed'] = False
    assert arbiter.arbitrate(snapshot(nav_command=reverse, **contact))[0] == 'halt'
    contact['contact_reverse_allowed'] = True
    assert arbiter.arbitrate(snapshot(nav_command=reverse, odometer=0.16, **contact))[0] == 'halt'
    assert arbiter.arbitrate(snapshot(bump_count=1))[0] == 'none'


def test_contact_needs_periodic_hazards_and_odometry():
    assert contact_sensor_blocker(set(), 0.49, 0.49) is None
    assert 'hazard report' in contact_sensor_blocker(set(), 0.5, 0)
    assert 'odometry' in contact_sensor_blocker(set(), 0, 0.5)
    assert '[2, 4]' in contact_sensor_blocker({4, 2}, 0, 0)


def test_reverse_summary_reports_tiny_constant_speed_and_a_missing_output():
    trace = ReverseCommandTrace()
    for now in (1.0, 1.1, 1.2):
        trace.observe('tour_cmd_vel', -0.08, now)
        trace.observe('nav_cmd_vel', -0.00048, now)
        trace.observe('cmd_vel', -0.00048, now)
    assert trace.summary_if_quiet(1.3) is None
    message = trace.summary_if_quiet(1.8)
    assert 'tour_cmd_vel -0.080000 m/s (3 negative samples)' in message
    assert 'nav_cmd_vel -0.000480 m/s (3 negative samples)' in message
    assert 'cmd_vel -0.000480 m/s (3 negative samples)' in message
    assert trace.summary_if_quiet(2.0) is None
    trace.observe('tour_cmd_vel', -0.08, 2.1)
    trace.observe('cmd_vel', 0.0, 2.2)
    assert 'cmd_vel no negative samples' in trace.summary_if_quiet(3.0)


def test_bumper_request_requires_sustained_eligible_halt():
    assert needs_bumper_backup(0.35, 'halt', None, None, False)
    for values in [(0.3, 'halt', None, None, False), (1, 'backup', None, None, False),
                   (1, 'halt', 'stale odom', None, False), (1, 'halt', None, None, True),
                   (1, 'halt', None, MotionCommand(0, 0), False)]:
        assert not needs_bumper_backup(*values)
    root = ElementTree.parse(Path(PACKAGE) / 'behavior_trees' / 'bumper_backup.xml')
    action, = root.find("BehaviorTree[@ID='ReleaseBumper']")
    assert action.tag == 'BackUp' and float(action.get('backup_dist')) == 0.10
    assert float(action.get('backup_speed')) == 0.08 and float(action.get('time_allowance')) == 3


def test_vetoed_reverse_pulse_does_not_mask_held_bumper_after_it_expires():
    pytest.importorskip('rclpy')
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TwistStamped
    from tour_guide_tb4.safety_layer import SafetyLayer

    node = Mock()
    params = {'base_bump_reflex': True, 'nav_timeout': 0.5, 'teleop_timeout': 0.75}
    node._param.side_effect = params.__getitem__
    node._bumped = True
    now = Mock()
    node.get_clock.return_value.now.return_value = now
    node._twist = SafetyLayer._twist
    node._avoidance.heading = None
    node._steering = 'nav'
    reverse = TwistStamped()
    reverse.twist.linear.x = -0.08
    SafetyLayer._on_smoothed(node, reverse)
    SafetyLayer._on_smoothed(node, TwistStamped())

    node._bump_started.to_msg.return_value = Time(sec=17)
    node._reversing_in_odom = False
    node._other_hazards = set()
    node._reverse_start_xy = None
    node._arbiter.arbitrate.return_value = ('halt', MotionCommand(0, 0))
    node._nav = MotionCommand(0, 0)  # filtered output stayed at zero
    node._teleop = None
    ages = {node._bump_started: 1.0, node._nav_time: 0.0, node._teleop_time: math.inf,
            node._hazard_time: 0.02, node._odom_time: 0.02}
    node._age.side_effect = ages.__getitem__
    for age, expected in [(0.1, Time()), (0.5, Time(sec=17))]:
        ages[now] = age
        SafetyLayer._step(node)
        node._bumper_pub.publish.assert_called_with(expected)
    node._reversing_in_odom = True
    SafetyLayer._step(node)
    node._bumper_pub.publish.assert_called_with(Time())


def test_nav2_turn_requires_successful_backup_and_reverses_turn_only_on_collision():
    tree = ElementTree.parse(Path(PACKAGE) / 'behavior_trees' / 'tour_recovery.xml')
    tour = tree.find("BehaviorTree[@ID='Tour']")
    for branch in ('Sequence', 'RoundRobin'):
        assert tour.find(f".//{branch}/SubTree[@ID='BackUpAndTurn']") is not None
    backup, turn = tree.find("BehaviorTree[@ID='BackUpAndTurn']/Sequence")
    assert backup.tag == 'BackUp' and 0 < float(backup.get('backup_dist')) < 0.15
    assert turn.tag == 'Fallback'
    left, alternate = turn
    check, right = alternate
    assert left.tag == right.tag == 'Spin'
    assert float(left.get('spin_dist')) == -float(right.get('spin_dist')) > 0
    assert alternate.tag == 'Sequence' and check.get('code') == 'spin_error_code == 703'


def test_stalled_reverse_expires_in_hardware_and_simulation():
    for hardware in (True, False):
        arbiter = build_safety_arbiter(base_bump_reflex=hardware)
        contact = dict(bumper_pressed=True, bump_count=1, contact_reverse_allowed=True)
        nav = MotionCommand(-0.05, 0.0) if hardware else None
        assert arbiter.arbitrate(snapshot(nav_command=nav, **contact))[0] == 'halt'
        contact['bumper_pressed'] = hardware
        assert arbiter.arbitrate(snapshot(nav_command=nav, now=2.0, **contact))[0] == 'backup'
        result = arbiter.arbitrate(snapshot(nav_command=nav, now=5.1, **contact))
        assert result[0] == ('halt' if hardware else 'none')


@pytest.mark.parametrize('nav', [MotionCommand(-0.1, 0.0), MotionCommand(0.0, 0.0),
                                 MotionCommand(0.0, 0.5)])
def test_final_arbiter_preserves_collision_monitored_commands(nav):
    front = FrontObstacleReport(0.05, 0.06, 0.1, 0.05)
    arbiter = build_safety_arbiter()
    recovery = snapshot(front=front, nav_command=nav)
    assert arbiter.arbitrate(recovery) == ('nav', nav)
    assert arbiter.arbitrate(snapshot())[0] == 'none'


def test_leg_log_and_speed_estimate(tmp_path):
    path = str(tmp_path / 'legs.csv')
    for i in range(6):
        append_leg(path, Leg(float(i), 'sim', 'a', 'b', 3.0, 20.0, 3.0 / 0.15 + 5.0))
    append_leg(path, Leg(9.0, 'real', 'a', 'b', 3.0, 20.0, 40.0))
    legs = load_legs(path, 'sim')
    assert len(legs) == 6
    assert abs(estimate_speed(legs, turn_overhead=5.0) - 0.15) < 1e-6
    assert estimate_speed(load_legs(path, 'real'), turn_overhead=5.0) is None
