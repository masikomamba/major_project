"""Full tours against the fake robot: blocked stops, pauses, time limits, timeouts."""

from conftest import FakeRobot, run

from tour_guide_tb4.commands import Command, parse_command
from tour_guide_tb4.tour_logic import (
    ACTIVE, FAILED, SUCCEEDED, TourConfig, TourController, TourState)


def make(planner, robot, **config):
    """Build a controller and collect the logged legs."""
    legs = []
    controller = TourController(planner, robot, TourConfig(**config),
                                on_leg=lambda *leg: legs.append(leg))
    return controller, legs


def test_full_tour_visits_every_stop_and_docks(planner, robot):
    controller, legs = make(planner, robot)
    reply = controller.handle(parse_command('start'))
    assert reply.startswith('Started')
    assert controller.state == TourState.UNDOCKING
    run(controller, robot)
    assert controller.visited == planner.plan().names
    assert controller.skipped == []
    assert robot.docked
    assert robot.goals[-1] == 'home'
    assert robot.said[0].startswith('Got it, a tour with 6 stops')
    assert len(legs) == 7  # six stops plus the drive home
    assert 'Tour done' in controller.last_result


def test_welcome_is_always_first(planner, robot):
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start lab_corner,welcome,workbench'))
    run(controller, robot)
    assert controller.visited[0] == 'welcome'
    assert set(controller.visited) == {'welcome', 'lab_corner', 'workbench'}


def test_blocked_stop_is_retried_once_then_skipped_and_replanned(planner, robot):
    robot.blocked.add('workbench')
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot)
    assert robot.goals.count('workbench') == 2   # first try + one retry
    assert ('workbench', 'navigation failed') in controller.skipped
    assert 'workbench' not in controller.visited
    assert len(controller.visited) == 5
    assert robot.docked


def test_stop_that_fails_once_is_still_visited(planner, robot):
    robot.fail_once.add('poster_boards')
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot)
    assert 'poster_boards' in controller.visited
    assert controller.skipped == []


def test_hanging_goal_times_out(planner, robot):
    robot.hang.add('lab_corner')
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot)
    assert ('lab_corner', 'timed out') in controller.skipped
    assert robot.goals.count('lab_corner') == 2
    assert controller.visited and robot.docked


def test_time_limit_drops_low_priority_stops_and_keeps_required(planner, robot):
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all 120'))
    assert controller.plan.dropped
    run(controller, robot)
    assert 'welcome' in controller.visited
    for dropped in ('lab_corner', 'workbench'):
        assert dropped not in controller.visited
    assert robot.said[0].startswith('Got it, a 2 minute tour')


def test_pause_and_resume_mid_drive(planner, robot):
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot, until=lambda: controller.state == TourState.NAVIGATING and
        controller.visited)
    target = controller.current.name
    assert controller.handle(Command('pause')) == 'Paused.'
    assert controller.state == TourState.PAUSED
    robot.t += 30.0
    controller.step()
    assert controller.state == TourState.PAUSED   # nothing moves while paused
    controller.handle(Command('resume'))
    assert controller.state == TourState.NAVIGATING
    run(controller, robot)
    assert target in controller.visited
    assert len(controller.visited) == 6


def test_pause_during_presentation_repeats_the_script(planner, robot):
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot, until=lambda: controller.state == TourState.PRESENTING)
    script = robot.said[-1]
    controller.handle(Command('pause'))
    controller.handle(Command('resume'))
    assert robot.said[-1] == script
    run(controller, robot)
    assert len(controller.visited) == 6


def test_skip_and_end_commands(planner, robot):
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot, until=lambda: controller.state == TourState.PRESENTING and
        controller.current.name != 'welcome')
    skipped = controller.current.name
    assert controller.handle(Command('skip')) == 'Skipped.'
    assert (skipped, 'skipped by operator') in controller.skipped
    run(controller, robot, until=lambda: controller.state == TourState.NAVIGATING)
    controller.handle(Command('end'))
    assert controller.state == TourState.RETURNING
    run(controller, robot)
    assert robot.docked
    assert any(reason == 'tour ended' for _, reason in controller.skipped)


def test_running_late_switches_to_short_scripts(planner, stops_file):
    slow_robot = FakeRobot(stops_file, slow=1.6)
    controller, _ = make(planner, slow_robot)
    controller.handle(parse_command('start all 270'))  # the full tour plans to ~263 s
    assert not controller.plan.dropped
    run(controller, slow_robot)
    shorts = [s.short_text for s in stops_file.stops]
    assert any(text in shorts for text in slow_robot.said)


def test_replanning_after_every_stop_drops_stops_when_slow(planner, stops_file):
    slow_robot = FakeRobot(stops_file, slow=2.5)
    controller, _ = make(planner, slow_robot)
    controller.handle(parse_command('start all 270'))
    run(controller, slow_robot)
    assert any(reason == 'dropped to stay on time' for _, reason in controller.skipped)
    assert controller.visited[0] == 'welcome'


def test_tag_check_spins_until_the_tag_shows(planner, robot):
    robot.tag_after_spins['welcome'] = 2
    controller, _ = make(planner, robot, tag_check=True)
    controller.handle(parse_command('start welcome'))
    run(controller, robot)
    assert robot.spins == 2
    assert controller.visited == ['welcome']


def test_missing_tag_relocalizes_then_presents_anyway(planner, robot):
    robot.tag_never.add('welcome')
    controller, _ = make(planner, robot, tag_check=True)
    controller.handle(parse_command('start welcome'))
    run(controller, robot)
    assert robot.relocalized == 1
    assert robot.goals.count('welcome') == 2
    assert controller.visited == ['welcome']


def test_follower_check_asks_visitor_to_follow(planner, robot):
    robot.follower = None
    controller, _ = make(planner, robot, follower_check=True, follower_max_wait=10.0)
    controller.handle(parse_command('start welcome,lab_corner'))
    run(controller, robot)
    assert 'Please follow me.' in robot.said
    assert controller.visited == ['welcome', 'lab_corner']


def test_override_freezes_the_leg_timer(planner, robot):
    robot.hang.add('welcome')
    controller, _ = make(planner, robot, leg_timeout_padding=5.0)
    controller.handle(parse_command('start welcome'))
    run(controller, robot, until=lambda: controller.state == TourState.NAVIGATING)
    robot.override = True       # someone is driving with the keyboard
    run(controller, robot, until=lambda: robot.t > 200.0)
    assert robot.goals.count('welcome') == 1   # no timeout while overridden


def test_failed_undock_ends_the_tour(planner, robot):
    robot.undock_fails = True
    controller, _ = make(planner, robot)
    controller.handle(parse_command('start all'))
    run(controller, robot)
    assert controller.state == TourState.IDLE
    assert 'failed' in controller.last_result
    assert robot.goals == []


def test_docked_tour_waits_for_navigation_after_undock(planner, robot):
    controller, _ = make(planner, robot)
    controller.navigation_startup = ACTIVE
    controller.handle(parse_command('start welcome'))
    run(controller, robot, until=lambda: controller.state == TourState.WAITING_FOR_NAVIGATION)
    assert not robot.docked and not robot.goals
    assert controller.handle(Command('start')).startswith('A tour is already')
    controller.step()
    assert not robot.goals
    controller.navigation_startup = SUCCEEDED
    controller.step()
    assert robot.goals == ['welcome']


def test_ending_or_failing_while_waiting_never_sends_a_goal(planner, robot):
    controller, _ = make(planner, robot)
    for outcome in ('end', 'failure'):
        robot.docked = True
        controller.navigation_startup = ACTIVE
        controller.handle(Command('start'))
        run(controller, robot, until=lambda: controller.state == TourState.WAITING_FOR_NAVIGATION)
        if outcome == 'end':
            controller.handle(Command('end'))
        else:
            controller.navigation_startup = FAILED
        controller.step()
        assert not controller.active and not robot.goals


def test_commands_rejected_in_the_wrong_state(planner, robot):
    controller, _ = make(planner, robot)
    assert controller.handle(Command('pause')) == 'Nothing to pause.'
    assert controller.handle(Command('end')) == 'No tour running.'
    controller.handle(parse_command('start'))
    assert controller.handle(parse_command('start')).startswith('A tour is already')
    assert 'stops' in controller.handle(parse_command('plan all 120'))
