"""Check delayed localization and lifecycle responses without driving a robot."""

import math
from concurrent.futures import Future
from unittest.mock import Mock

import pytest

from tour_guide_tb4.commands import Command


@pytest.fixture
def controller_type():
    pytest.importorskip('rclpy')
    from tour_guide_tb4.tour_controller import TourGuideNode
    return TourGuideNode


def test_navigation_goal_includes_selected_tree(controller_type):
    from geometry_msgs.msg import PoseStamped
    from tour_guide_tb4.tour_controller import RosTourRobot

    robot = Mock()
    robot._node.pose_stamped.return_value = PoseStamped()
    robot._node.param.return_value = '/workspace/share/behavior_trees/tour_recovery.xml'
    RosTourRobot._send_nav_pose(robot, Mock())
    robot._node.param.assert_called_once_with('tour_behavior_tree')
    goal, = robot._nav.send.call_args.args
    assert goal.behavior_tree == robot._node.param.return_value
    assert goal.pose == robot._node.pose_stamped.return_value


@pytest.mark.parametrize('outcome', ['canceled', 'rejected', 'operator', 'succeeded'])
def test_bumper_interruption_waits_for_terminal_cancellation(controller_type, outcome):
    from action_msgs.msg import GoalStatus
    from tour_guide_tb4.tour_controller import ActionRunner
    from tour_guide_tb4.tour_logic import ACTIVE

    runner = ActionRunner.__new__(ActionRunner)
    runner._node = Mock()
    runner.status = ACTIVE
    runner._handle = Mock()
    runner._handle_token = runner._token = 1
    runner._after_cancel = None
    ack = Future()
    runner._handle.cancel_goal_async.return_value = ack
    start_backup = Mock()
    assert runner.interrupt(start_backup)
    assert not runner.interrupt(start_backup)
    ack.set_result(Mock(goals_canceling=[] if outcome == 'rejected' else [Mock()]))
    start_backup.assert_not_called()
    if outcome == 'operator':
        runner.cancel()
    result = Future()
    result.set_result(Mock(status=(GoalStatus.STATUS_SUCCEEDED if outcome == 'succeeded'
                                   else GoalStatus.STATUS_CANCELED)))
    runner._on_result(result, 1)
    assert start_backup.call_count == int(outcome == 'canceled')


def test_detour_uses_scan_time_even_if_map_transform_arrives_late(controller_type):
    from geometry_msgs.msg import PointStamped, TransformStamped
    from rclpy.time import Time
    from tf2_ros import TransformException
    from tour_guide_tb4.tour_controller import RosTourRobot

    robot = Mock()
    robot.override_active.return_value = False
    robot._age.return_value = 0.2
    robot._node.get_clock.return_value.clock_type = Time().clock_type
    robot._node.param.return_value = 'map'
    point = PointStamped()
    point.header.frame_id = 'base_link'
    point.header.stamp.sec = 11
    point.point.x, point.point.y = 0.6, 0.4
    robot._detour_point = point
    transform = TransformStamped()
    transform.transform.translation.x = 3.0
    transform.transform.rotation.z = transform.transform.rotation.w = math.sqrt(0.5)
    lookup = robot._node._tf_buffer.lookup_transform
    lookup.side_effect = [TransformException('Waiting for odometry'), transform]
    RosTourRobot._try_detour(robot)
    robot._leg.suggest.assert_not_called()
    RosTourRobot._try_detour(robot)
    origin, waypoint, stamp, _ = robot._leg.suggest.call_args.args
    assert (origin.x, origin.y) == (3, 0)
    assert (waypoint.x, waypoint.y) == pytest.approx((2.6, 0.6))
    assert stamp == 11 and robot._detour_point is None


def test_waits_for_tf_and_service_before_startup(controller_type):
    node = Mock()
    node.lookup_pose.return_value = None
    for _ in range(10):
        controller_type._maybe_start_navigation(node)
    node._nav_manager.call_async.assert_not_called()
    node.lookup_pose.return_value = (1, 2, 0)
    node._nav_manager.service_is_ready.return_value = False
    controller_type._maybe_start_navigation(node)
    node._nav_manager.call_async.assert_not_called()
    node._nav_timer.cancel.assert_not_called()
    node._nav_manager.service_is_ready.return_value = True
    controller_type._maybe_start_navigation(node)
    node._nav_timer.cancel.assert_called_once()
    request, = node._nav_manager.call_async.call_args.args
    assert request.command == request.STARTUP


@pytest.mark.parametrize('success', [False, True])
def test_start_requires_successful_activation(controller_type, success):
    node = Mock()
    node.tour.active = False
    node.tour.handle.return_value = 'Started'
    future = Mock()
    future.exception.return_value = None
    future.result.return_value.success = success
    controller_type._on_navigation_started(node, future)
    command = Command('start')
    reply = controller_type._apply(node, command)
    if success:
        node.tour.handle.assert_called_once_with(command)
        assert reply == 'Started'
    else:
        node.tour.handle.assert_not_called()
        assert 'Nav2 startup failed' in reply


@pytest.mark.parametrize('docked', [True, False, None])
def test_early_start_requires_confirmed_dock(controller_type, docked):
    node = Mock()
    node.tour.active = False
    node.tour.navigation_startup = 'active'
    node.tour.config.undock_at_start = True
    node.tour.handle.return_value = 'Started'
    node._navigation_wait = 'Waiting for localization.'
    node.robot.is_docked.return_value = docked
    reply = controller_type._apply(node, Command('start'))
    assert node.tour.handle.called == (docked is True)
    assert reply.startswith('Started' if docked else 'Cannot start')


def test_seed_respects_existing_pose_and_dock_status(controller_type):
    node = Mock()
    controller_type._maybe_set_initial_pose(node)
    node._pose_timer.cancel.assert_called_once()
    node._initial_pose_pub.publish.assert_not_called()
    node.lookup_pose.return_value = None
    node.robot.is_docked.return_value = None
    controller_type._maybe_set_initial_pose(node)
    node._initial_pose_pub.publish.assert_not_called()
