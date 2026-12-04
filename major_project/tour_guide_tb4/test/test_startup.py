"""Check delayed localization and lifecycle responses without driving a robot."""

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
    RosTourRobot.navigate(robot, Mock())
    robot._node.param.assert_called_once_with('tour_behavior_tree')
    goal, = robot._nav.send.call_args.args
    assert goal.behavior_tree == robot._node.param.return_value
    assert goal.pose == robot._node.pose_stamped.return_value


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
