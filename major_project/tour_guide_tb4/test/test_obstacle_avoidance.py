"""Exercise the tour's command filter with synthetic laser scans in mounting coordinates."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from reactive_tb4.behaviors import MotionCommand, STOP
from tour_guide_tb4.obstacle_avoidance import ObstacleAvoidance, project_front


FORWARD = MotionCommand(0.2, 0.0)


def scan(points=(), *, roll=False, offset=0.0, background=math.inf):
    ranges = [background] * 181
    for degrees, distance in points:
        ranges[90 + degrees] = distance
    msg = SimpleNamespace(angle_min=-math.pi / 2, angle_increment=math.pi / 180,
                          range_min=0.08, range_max=12.0, ranges=ranges)
    transform = SimpleNamespace(
        rotation=SimpleNamespace(x=float(roll), y=0.0, z=0.0, w=float(not roll)),
        translation=SimpleNamespace(x=offset, y=0.0))
    return project_front(msg, transform, 0.175, math.pi / 3, 0.30, 0.38)


@pytest.mark.parametrize('side', [-1, 1])
def test_nav2_detour_then_avoid_then_resume(side):
    steering = ObstacleAvoidance()
    close = scan([(side * 20, 0.35)])
    detour = MotionCommand(0.2, -side * 1.0)
    turn = MotionCommand(0.0, -side * 0.6)
    assert steering.select(detour, close, 0) == ('nav', detour)
    assert steering.select(FORWARD, close, 1)[1] == turn
    assert steering.select(MotionCommand(0.2, -side * 0.02), close, 1.1)[1] == turn
    assert steering.select(detour, close, 1.2) == ('nav', detour)
    assert steering.select(FORWARD, scan(), 2) == ('nav', FORWARD)


def test_hold_for_replan_and_resume_after_opening():
    steering = ObstacleAvoidance()
    boxed = scan([(-18, 0.31), (15, 0.40)])
    assert steering.select(FORWARD, boxed, 0) == ('blocked', STOP)
    assert steering.select(MotionCommand(0.0, 0.6), boxed, 0.1) == ('blocked', STOP)
    assert steering.select(FORWARD, scan([(15, 0.4)]), 1)[0] == 'avoid right'
    assert steering.select(FORWARD, scan(), 2) == ('nav', FORWARD)


def test_hysteresis_and_turn_time_limit():
    steering = ObstacleAvoidance()
    at_edge = scan([(5, 0.50)])
    assert steering.select(FORWARD, at_edge, 0)[0] == 'nav'
    assert steering.select(FORWARD, scan([(5, 0.40)]), 1)[0] == 'avoid right'
    assert steering.select(FORWARD, at_edge, 2)[0] == 'avoid right'
    assert steering.select(FORWARD, at_edge, 3) == ('blocked', STOP)
    assert steering.select(FORWARD, scan(), 5) == ('nav', FORWARD)


def test_off_path_obstacle_and_transform():
    steering = ObstacleAvoidance()
    assert steering.select(FORWARD, scan([(45, 0.38)]), 0) == ('nav', FORWARD)
    inverted = scan([(15, 0.40)], roll=True, offset=0.02)
    assert inverted.front.left_clearance == math.inf
    assert inverted.points[0][0] == pytest.approx(0.4 * math.cos(math.pi / 12) + 0.02)
    assert steering.select(FORWARD, inverted, 1)[0] == 'avoid left'


@pytest.mark.parametrize('closed_side', [-1, 1])
def test_centered_can_and_a_single_robot_width_opening(closed_side):
    # The can straddles the centerline. A farther wall blocks one detour
    # outside the old 0.38 m release zone; Nav2 is initially steering that way.
    can = [(deg, 0.40) for deg in range(-12, 13)]
    wall = [(closed_side * deg, 0.76) for deg in range(13, 91)]
    view = scan(can + wall)
    steering = ObstacleAvoidance()
    mode, command = steering.select(MotionCommand(0.2, closed_side * 0.02), view, 0)
    assert mode.startswith('avoid')
    assert command == MotionCommand(0, -closed_side * 0.6)
    assert steering.heading * closed_side < 0
    spin = MotionCommand(0, -closed_side * 0.5)
    assert steering.select(spin, view, 0.1) == ('nav', spin)
    assert steering.select(MotionCommand(0, -spin.angular), view, 0.2) == ('blocked', STOP)


@pytest.mark.parametrize('slit', [False, True])
def test_spanning_board_or_narrow_slit_holds(slit):
    wall = [(deg, 0.40 / math.cos(math.radians(deg))) for deg in range(-85, 86)
            if not (slit and 20 < deg < 42)]
    view = scan(wall)
    assert not view.headings
    assert ObstacleAvoidance().select(FORWARD, view, 0) == ('blocked', STOP)


def test_unknown_or_shallow_scan_cannot_supply_a_gap():
    can = [(deg, 0.4) for deg in range(-5, 6)]
    for background in (math.nan, 0.75):
        assert not scan(can, background=background).headings


def test_keep_detour_side_across_centerline_noise():
    steering = ObstacleAvoidance()
    can = [(deg, 0.4) for deg in range(-10, 11)]
    view = scan(can)
    first = steering.select(FORWARD, view, 0)[1]
    noisy = scan(can + [(5, 0.39)])
    assert steering.select(MotionCommand(0.2, -0.01), noisy, 0.1)[1] == first


@pytest.mark.parametrize('open_side', [-1, 1])
def test_turns_on_first_command_with_a_wall_beyond_the_detour(open_side):
    # A centered obstacle is 40 cm away. Only one side has clearance, and the
    # outer beams there intersect a side wall beyond the robot's intended path.
    rays = [(a, 0.4) for a in range(-5, 6)]
    for a in range(-90, 91):
        if abs(a) > 5:
            wall_y = 0.9 if a * open_side > 0 else 0.5
            rays.append((a, wall_y / abs(math.sin(math.radians(a)))))
    steering = ObstacleAvoidance()
    view = scan(rays)
    assert steering.select(FORWARD, view, 0)[1] == MotionCommand(0, open_side * 0.6)
    assert steering.heading * open_side > 0
    # Without evidence through the chosen opening, hold again.
    unknown = scan(rays + [(a * open_side, math.nan) for a in range(35, 46)])
    assert steering.select(FORWARD, unknown, 0.1) == ('blocked', STOP)
    assert steering.block_reason == 'no observed robot-width detour'


def test_missing_front_observations_and_recovery_commands():
    steering = ObstacleAvoidance()
    missing = scan([(15, 0.40)], background=math.nan)
    assert missing is None
    assert steering.select(FORWARD, missing, 0) == ('scan unavailable', STOP)
    close = scan([(15, 0.35)])
    assert steering.select(FORWARD, close, 1)[0] == 'avoid right'
    for command in (STOP, MotionCommand(-0.1, 0.0)):
        assert steering.select(command, missing, 2) == ('nav', command)
    spin = MotionCommand(0.0, -0.5)
    assert steering.select(spin, close, 3) == ('nav', spin)


def test_ros_relay_keeps_stamp_and_stops_on_stale_scan():
    pytest.importorskip('rclpy')
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TwistStamped
    from tour_guide_tb4.safety_layer import SafetyLayer

    node = Mock()
    node._twist = SafetyLayer._twist
    node._avoidance = ObstacleAvoidance()
    node._front_scan = scan([(15, 0.35)])
    node._bumped = False
    node._age.side_effect = [0.1, 1.1]
    node._detour_distance = 0.85
    node._param.side_effect = {'escape_enabled': True, 'scan_timeout': 1.0,
                               'base_frame': 'base_link'}.__getitem__
    node._scan_time.to_msg.return_value = Time(sec=101)
    for expected_angular in (-0.6, 0.0):
        msg = TwistStamped()
        msg.header.stamp.sec = 101
        msg.twist.linear.x = 0.2
        SafetyLayer._on_smoothed(node, msg)
        published, = node._steered_pub.publish.call_args.args
        assert published.header.stamp.sec == 101
        assert published.twist.linear.x == 0.0
        assert published.twist.angular.z == expected_angular
    waypoint, = node._via_pub.publish.call_args.args
    assert node._via_pub.publish.call_count == 1
    assert waypoint.header.frame_id == 'base_link' and waypoint.header.stamp.sec == 101
    assert waypoint.point.x > 0 and waypoint.point.y < 0
