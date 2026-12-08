"""Check actual goal handoffs and the tour-facing result using a fake Nav2 action server."""

import math
from types import SimpleNamespace

import pytest

from reactive_tb4.behaviors import MotionCommand
from tour_guide_tb4.detour import DetourLeg
from tour_guide_tb4.obstacle_avoidance import ObstacleAvoidance, project_front
from tour_guide_tb4.stops import Pose2D
from tour_guide_tb4.tour_logic import ACTIVE, FAILED, IDLE_STATUS, SUCCEEDED


ORIGIN = Pose2D(0, 0)
EXHIBIT = Pose2D(3, 0)
VIA = Pose2D(0.60, 0.60, math.pi / 4)


def make_leg():
    goals = []
    runner = SimpleNamespace(status=IDLE_STATUS, interrupting=False, callback=None, clock=12.0)

    def send(pose):
        runner.status = ACTIVE
        goals.append(pose)

    def cancel():
        runner.status = IDLE_STATUS
        runner.interrupting = False
        runner.callback = None

    def interrupt(callback):
        if runner.interrupting:
            return False
        runner.interrupting = True
        runner.callback = callback
        return True

    runner.cancel = cancel
    runner.interrupt = interrupt
    return DetourLeg(runner, send, lambda message: None, lambda: runner.clock,
                     lambda pose: send(('backup', pose))), goals


@pytest.mark.parametrize('target', [EXHIBIT, VIA])
@pytest.mark.parametrize('outcome', [SUCCEEDED, FAILED])
def test_held_bump_interrupts_once_and_restores_target(target, outcome):
    leg, goals = make_leg()
    leg.start(EXHIBIT, 10)
    if target == VIA:
        leg.suggest(ORIGIN, VIA, 11.0, 11.1)
    press = 11_500_000_000
    leg.contact_report(press)
    assert goals[-1] == target and leg.runner.interrupting
    leg.suggest(ORIGIN, VIA, 12.0, 12.0)
    leg.runner.interrupting = False
    leg.runner.callback()
    assert goals[-1] == ('backup', target)
    leg.runner.status = outcome
    assert leg.status(12.2) == ACTIVE and goals[-1] == target
    leg.contact_report(press)
    assert not leg.runner.interrupting


@pytest.mark.parametrize('reason', ['released', 'stale', 'operator cancel'])
def test_bumper_permission_rechecked_after_navigation_stops(reason):
    leg, goals = make_leg()
    leg.contact_report(9_000_000_000)  # idle
    leg.start(EXHIBIT, 10)
    leg.contact_report(9_000_000_000)  # contact belongs to an earlier leg
    assert not leg.runner.interrupting
    leg.contact_report(11_000_000_000)
    if reason == 'operator cancel':
        leg.cancel()
        assert leg.runner.callback is None and leg.status(13) == IDLE_STATUS
    else:
        if reason == 'released':
            leg.contact_report(0)
        else:
            leg.runner.clock += 0.6
        leg.runner.callback()
        assert goals == [EXHIBIT, EXHIBIT] and not leg.backing


@pytest.mark.parametrize('outcome', [SUCCEEDED, FAILED])
def test_replan_through_gap_then_rejoin_original_goal(outcome):
    leg, goals = make_leg()
    leg.start(EXHIBIT, 10.0)
    leg.suggest(ORIGIN, VIA, 11.0, 11.1)
    leg.suggest(ORIGIN, VIA, 11.2, 11.3)
    assert goals == [EXHIBIT, VIA] and leg.status(12) == ACTIVE
    leg.runner.status = outcome
    assert leg.status(13) == ACTIVE
    leg.suggest(ORIGIN, VIA, 13.2, 13.3)
    assert goals == [EXHIBIT, VIA, EXHIBIT]
    leg.runner.status = SUCCEEDED
    assert leg.status(14) == SUCCEEDED


def test_cancel_and_new_leg_ignore_delayed_suggestions_and_detour_results():
    leg, goals = make_leg()
    leg.start(EXHIBIT, 10)
    for stamp in (9.9, 10.2, 12.1):
        leg.suggest(ORIGIN, VIA, stamp, 12)
    assert goals == [EXHIBIT]
    leg.suggest(ORIGIN, VIA, 12, 12.1)
    leg.cancel()
    leg.suggest(ORIGIN, VIA, 12, 12.2)
    assert leg.status(13) == IDLE_STATUS
    leg.start(ORIGIN, 14)
    leg.suggest(ORIGIN, VIA, 13.8, 14.1)
    assert goals == [EXHIBIT, VIA, ORIGIN]


def test_drive_through_opening_before_returning_to_original_line():
    # A simple follower always heads for its current goal. Left on the original
    # goal it would keep pointing straight through this 26 cm diameter can.
    leg, goals = make_leg()
    robot = Pose2D(-1.1, 0)
    leg.start(EXHIBIT, 0)
    steer = ObstacleAvoidance()
    mount = SimpleNamespace(rotation=SimpleNamespace(x=0, y=0, z=0, w=1),
                            translation=SimpleNamespace(x=0, y=0))
    for tick in range(400):
        now = tick / 10
        target = goals[-1]
        if robot.distance_to(target) < 0.20:
            leg.runner.status = SUCCEEDED
            if leg.status(now) == SUCCEEDED:
                break
            continue
        angle = math.atan2(target.y - robot.y, target.x - robot.x) - robot.yaw
        error = math.atan2(math.sin(angle), math.cos(angle))
        cmd = MotionCommand(0 if abs(error) > 0.15 else 0.25, max(-0.6, min(0.6, error * 2)))
        ranges = []
        for deg in range(-90, 91):
            bearing = robot.yaw + math.radians(deg)
            along = -(robot.x * math.cos(bearing) + robot.y * math.sin(bearing))
            across = robot.x * math.sin(bearing) - robot.y * math.cos(bearing)
            hit = along > 0 and abs(across) < 0.13
            ranges.append(along - math.sqrt(0.13**2 - across**2) if hit else math.inf)
        lidar = SimpleNamespace(angle_min=-math.pi / 2, angle_increment=math.pi / 180,
                                range_min=0.08, range_max=12.0, ranges=ranges)
        view = project_front(lidar, mount, steer.radius, math.pi / 3, steer.trigger, steer.release)
        _, motion = steer.select(cmd, view, now)
        if steer.heading is not None:
            yaw = robot.yaw + steer.heading
            waypoint = Pose2D(robot.x + 0.85 * math.cos(yaw), robot.y + 0.85 * math.sin(yaw), yaw)
            leg.suggest(robot, waypoint, now, now)
        robot = Pose2D(robot.x + 0.1 * motion.linear * math.cos(robot.yaw),
                       robot.y + 0.1 * motion.linear * math.sin(robot.yaw),
                       robot.yaw + 0.1 * motion.angular)
        assert math.hypot(robot.x, robot.y) > steer.radius + 0.13
    assert len(goals) == 3 and goals[0] == goals[2] == EXHIBIT
    assert abs(goals[1].y) > 0.3 and robot.distance_to(EXHIBIT) < 0.20
