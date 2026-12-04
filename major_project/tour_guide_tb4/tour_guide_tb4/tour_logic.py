"""The tour controller's state machine (the middle layer), with no ROS in it.

It takes the ordered stop list from the planner and walks through it:

    IDLE -> UNDOCKING -> NAVIGATING -> (CHECKING_TAG) -> PRESENTING
         -> (CHECKING_FOLLOWER) -> NAVIGATING ... -> RETURNING -> DOCKING -> IDLE

Operators can start, pause, resume, skip or end at any time. Like the
priority arbiter in Project 1, an operator command always beats the plan.

The robot itself is hidden behind :class:`TourRobot`. The ROS node implements
it with Nav2 and Create 3 actions; the unit tests implement it with a fake
robot that runs on a fake clock. That is how we test full tours (blocked stops,
pauses, time limits, timeouts) without Gazebo.
"""

from dataclasses import dataclass
import math
from typing import Callable, List, Optional, Tuple

from tour_guide_tb4.commands import Command
from tour_guide_tb4.planner import PlannedStop, TourPlan, TourPlanner
from tour_guide_tb4.speech_parse import describe_seconds
from tour_guide_tb4.stops import Pose2D

# Status strings that TourRobot's *_status() methods return.
IDLE_STATUS, ACTIVE, SUCCEEDED, FAILED = 'idle', 'active', 'succeeded', 'failed'


class TourRobot:
    """Everything the tour logic needs from the robot.

    Long actions (navigate, dock, undock, spin) start with one call and are
    then polled with the matching ``*_status()`` call.
    """

    def now(self) -> float:
        """Return the current time in seconds."""
        raise NotImplementedError

    def pose(self) -> Optional[Pose2D]:
        """Return the robot's pose on the map, or None if not localized yet."""
        return None

    def is_docked(self) -> Optional[bool]:
        """Return True/False if known, None if the dock status is unknown."""
        return None

    def start_undock(self) -> None:
        """Begin undocking."""

    def cancel_undock(self) -> None:
        """Cancel an unfinished undock action."""

    def start_dock(self) -> None:
        """Begin docking."""

    def dock_status(self) -> str:
        """Return the status of the last dock/undock request."""
        return SUCCEEDED

    def navigate(self, pose: Pose2D) -> None:
        """Send a navigation goal (replaces any current goal)."""
        raise NotImplementedError

    def cancel_navigation(self) -> None:
        """Cancel the current navigation goal, if any."""

    def nav_status(self) -> str:
        """Return the status of the last navigation goal."""
        raise NotImplementedError

    def say(self, text: str) -> None:
        """Start saying ``text`` (replaces anything being said)."""

    def stop_speaking(self) -> None:
        """Stop talking right away."""

    def is_speaking(self) -> bool:
        """Return True while speech is still playing."""
        return False

    def tag_visible(self, tag_id: int) -> bool:
        """Return True if the camera sees AprilTag ``tag_id`` right now."""
        return True

    def start_spin(self, angle: float) -> None:
        """Begin turning in place by ``angle`` radians."""

    def spin_status(self) -> str:
        """Return the status of the last spin."""
        return SUCCEEDED

    def cancel_spin(self) -> None:
        """Stop the current spin."""

    def relocalize(self) -> None:
        """Ask localization to take a fresh look (e.g. AMCL no-motion update)."""

    def follower_distance(self) -> Optional[float]:
        """Return the distance to a person behind the robot, or None if nobody."""
        return 0.0

    def override_active(self) -> bool:
        """Return True while the safety layer or a human has the wheels."""
        return False


@dataclass
class TourConfig:
    """Tuning for the tour controller."""

    retries: int = 1                      # extra attempts per stop before skipping it
    leg_timeout_factor: float = 2.0       # leg timeout = factor * expected + padding
    leg_timeout_padding: float = 20.0     # s
    undock_timeout: float = 40.0          # s
    dock_timeout: float = 90.0            # s
    undock_at_start: bool = True
    dock_at_end: bool = True
    replan_every_stop: bool = True        # re-run the planner after each presentation
    late_short_scripts: bool = True       # use the short script when running late
    announce_plan: bool = True
    goodbye_text: str = "That's the end of the tour. Thanks for coming! I'm heading back " \
                        'to my dock now.'
    end_text: str = 'Ending the tour. Thanks for coming! I am heading back to my dock.'
    tag_check: bool = False               # confirm the AprilTag at each stop
    tag_wait: float = 2.0                 # s to look for the tag before turning
    tag_spin_step: float = math.pi / 4.0  # rad per search turn
    tag_spin_max: float = 2.0 * math.pi   # give up after a full turn
    skip_if_tag_missing: bool = False     # False: present anyway if the tag never shows up
    follower_check: bool = False          # make sure the visitor is behind us before leaving
    follower_prompt_interval: float = 6.0  # s between "Please follow me" prompts
    follower_max_wait: float = 20.0       # s before going on anyway
    follow_prompt: str = 'Please follow me.'


class TourState:
    """Names of the controller states."""

    IDLE = 'idle'
    UNDOCKING = 'undocking'
    WAITING_FOR_NAVIGATION = 'waiting_for_navigation'
    NAVIGATING = 'navigating'
    CHECKING_TAG = 'checking_tag'
    PRESENTING = 'presenting'
    CHECKING_FOLLOWER = 'checking_follower'
    RETURNING = 'returning'
    DOCKING = 'docking'
    PAUSED = 'paused'


LegCallback = Callable[[str, str, float, float, float], None]


class TourController:
    """Runs one tour at a time. Call :meth:`step` regularly (e.g. 5 Hz)."""

    def __init__(self, planner: TourPlanner, robot: TourRobot,
                 config: Optional[TourConfig] = None,
                 on_event: Optional[Callable[[str], None]] = None,
                 on_leg: Optional[LegCallback] = None):
        """Store collaborators; the tour starts in IDLE."""
        self.planner = planner
        self.robot = robot
        self.config = config or TourConfig()
        self._on_event = on_event
        self._on_leg = on_leg
        self.events: List[Tuple[float, str]] = []
        self.navigation_startup = SUCCEEDED  # standalone tours use externally managed Nav2
        self._reset()

    # ------------------------------------------------------------- state
    def _reset(self) -> None:
        self.state = TourState.IDLE
        self.plan: Optional[TourPlan] = None
        self.queue: List[PlannedStop] = []
        self.visited: List[str] = []
        self.skipped: List[Tuple[str, str]] = []
        self.time_limit: Optional[float] = None
        self.tour_start = 0.0
        self.last_result = ''
        self._paused_from: Optional[str] = None
        self._ending = False
        self._attempt = 0
        self._leg_clock = 0.0
        self._leg_timeout = math.inf
        self._leg_from = 'home'
        self._leg_expected = 0.0
        self._leg_distance = 0.0
        self._last_step: Optional[float] = None
        self._timer_start = 0.0
        self._spinning = False
        self._spun = 0.0
        self._tag_relocalized = False
        self._last_prompt: Optional[float] = None
        self._presenting_short = False

    def _event(self, text: str) -> None:
        self.events.append((self.robot.now(), text))
        if self._on_event:
            self._on_event(text)

    @property
    def active(self) -> bool:
        """Return True while a tour is running (including paused)."""
        return self.state != TourState.IDLE

    @property
    def current(self) -> Optional[PlannedStop]:
        """Return the stop we are heading to or presenting, if any."""
        return self.queue[0] if self.queue else None

    def elapsed(self) -> float:
        """Return seconds since the tour started (pauses count)."""
        return self.robot.now() - self.tour_start if self.active else 0.0

    def time_left(self) -> Optional[float]:
        """Return the seconds left in the visitor's budget, or None without a limit."""
        if self.time_limit is None:
            return None
        return self.time_limit - self.elapsed()

    def status(self) -> dict:
        """Return a summary for the status topic, the web page and logs."""
        left = self.time_left()
        return {
            'state': self.state,
            'paused_from': self._paused_from,
            'current': self.current.name if self.current else None,
            'remaining': [p.name for p in self.queue],
            'visited': list(self.visited),
            'skipped': [name for name, _ in self.skipped],
            'elapsed': round(self.elapsed(), 1),
            'time_limit': self.time_limit,
            'time_left': None if left is None else round(left, 1),
            'planned_total': round(self.plan.total_time, 1) if self.plan else None,
            'short_script': self._presenting_short if self.state == TourState.PRESENTING
            else None,
            'last_event': self.events[-1][1] if self.events else '',
            'last_result': self.last_result,
        }

    # ---------------------------------------------------------- commands
    def handle(self, command: Command) -> str:
        """Apply an operator command and return a short reply."""
        handler = {
            'start': self._cmd_start, 'plan': self._cmd_plan, 'pause': self._cmd_pause,
            'resume': self._cmd_resume, 'skip': self._cmd_skip, 'end': self._cmd_end,
            'status': lambda _: str(self.status()),
        }[command.kind]
        return handler(command)

    def _plan_from_here(self) -> Optional[Pose2D]:
        """Plan from home if docked or not localized, else from the current pose."""
        if self.robot.is_docked():
            return None
        return self.robot.pose()

    def _cmd_plan(self, command: Command) -> str:
        try:
            plan = self.planner.plan(command.stops, command.time_limit, self._plan_from_here())
        except KeyError as error:
            return f'Error: {error.args[0]}'
        return plan.summary()

    def _cmd_start(self, command: Command) -> str:
        if self.active:
            return 'A tour is already running. Say "end" first.'
        try:
            plan = self.planner.plan(command.stops, command.time_limit, self._plan_from_here())
        except KeyError as error:
            return f'Error: {error.args[0]}'
        if not plan.stops:
            self.robot.say("Sorry, I can't fit any stops into that tour.")
            return 'Nothing to do: ' + plan.summary()
        self._reset()
        self.plan = plan
        self.queue = list(plan.stops)
        self.time_limit = command.time_limit
        self.tour_start = self.robot.now()
        self._event('Tour started: ' + plan.summary())
        if self.config.announce_plan:
            self.robot.say(self._announcement(plan))
        if self.config.undock_at_start and self.robot.is_docked():
            self.robot.start_undock()
            self._enter(TourState.UNDOCKING)
        else:
            self._go_next()
        return 'Started: ' + plan.summary()

    def _announcement(self, plan: TourPlan) -> str:
        count = len(plan.stops)
        stops = f'{count} stop' + ('' if count == 1 else 's')
        if self.time_limit is not None:
            text = f'Got it, a {describe_seconds(self.time_limit)} tour with {stops}.'
        else:
            text = f'Got it, a tour with {stops}. It takes about ' \
                   f'{max(1, round(plan.total_time / 60.0))} minutes.'
        if plan.over_budget:
            text += " That's a little longer than you asked for, but those stops are required."
        return text

    def _cmd_pause(self, _: Command) -> str:
        if self.state in (TourState.IDLE, TourState.PAUSED):
            return 'Nothing to pause.'
        if self.state in (TourState.UNDOCKING, TourState.DOCKING):
            return 'Cannot pause while docking or undocking.'
        self._halt_activity()
        self._paused_from = self.state
        self._enter(TourState.PAUSED)
        self._event('Paused')
        self.robot.say('Pausing the tour.')
        return 'Paused.'

    def _cmd_resume(self, _: Command) -> str:
        if self.state != TourState.PAUSED:
            return 'Not paused.'
        resume_to, self._paused_from = self._paused_from, None
        self._event('Resumed')
        if resume_to == TourState.RETURNING:
            self._return_home(announce=False)
        elif resume_to == TourState.WAITING_FOR_NAVIGATION:
            self._enter(TourState.WAITING_FOR_NAVIGATION)
        elif resume_to == TourState.NAVIGATING:
            self._replan()  # the pause used up time; maybe drop something
            self._go_next(keep_attempt=True)
        elif resume_to == TourState.PRESENTING:
            self._start_presentation()
        elif resume_to == TourState.CHECKING_TAG:
            self._start_tag_check()
        else:
            self._start_follower_check()
        return 'Resumed.'

    def _cmd_skip(self, _: Command) -> str:
        state = self.state if self.state != TourState.PAUSED else self._paused_from
        if state in (TourState.NAVIGATING, TourState.CHECKING_TAG, TourState.PRESENTING):
            self._halt_activity()
            self._paused_from = None
            self._skip_current('skipped by operator')
            return 'Skipped.'
        if state == TourState.CHECKING_FOLLOWER:
            self._paused_from = None
            self._go_next()
            return 'Not waiting any longer.'
        return 'Nothing to skip right now.'

    def _cmd_end(self, _: Command) -> str:
        if self.state == TourState.IDLE:
            return 'No tour running.'
        if self.state in (TourState.RETURNING, TourState.DOCKING) or self._ending:
            return 'Already heading home.'
        for planned in self.queue:
            self.skipped.append((planned.name, 'tour ended'))
        self.queue = []
        self._ending = True
        self._event('Tour ended by operator')
        if self.state == TourState.UNDOCKING:
            return 'Ending after undocking.'
        if self.state == TourState.WAITING_FOR_NAVIGATION or (
                self.state == TourState.PAUSED and
                self._paused_from == TourState.WAITING_FOR_NAVIGATION):
            self._finish('Tour ended before navigation')
            return 'Ended.'
        self._halt_activity()
        self._paused_from = None
        self.robot.say(self.config.end_text)
        self._return_home(announce=False)
        return 'Ending the tour, going home.'

    # ---------------------------------------------------------- helpers
    def _enter(self, state: str) -> None:
        self.state = state
        self._timer_start = self.robot.now()

    def _halt_activity(self) -> None:
        """Stop whatever the robot is doing right now (driving, talking, turning)."""
        if self.state in (TourState.NAVIGATING, TourState.RETURNING):
            self.robot.cancel_navigation()
        if self.state == TourState.CHECKING_TAG and self._spinning:
            self.robot.cancel_spin()
            self._spinning = False
        if self.state == TourState.PRESENTING:
            self.robot.stop_speaking()

    def _where(self) -> Pose2D:
        pose = self.robot.pose()
        if pose is not None:
            return pose
        return self.current.stop.pose if self.current else self.planner.stops_file.home

    def _replan(self) -> None:
        """Re-run the planner for the stops left, using only the time left."""
        if not self.queue:
            return
        names = [p.name for p in self.queue]
        new_plan = self.planner.plan(names, self.time_left(), self._where())
        for name in new_plan.dropped + new_plan.unreachable:
            reason = 'dropped to stay on time' if name in new_plan.dropped else 'unreachable'
            self.skipped.append((name, reason))
            self._event(f'Skipping {name}: {reason}')
        if new_plan.names != names:
            self._event('Replanned: ' + new_plan.summary())
        self.plan = new_plan
        self.queue = list(new_plan.stops)

    def _go_next(self, keep_attempt: bool = False) -> None:
        if not self.queue:
            self._return_home()
            return
        if not keep_attempt:
            self._attempt = 0
            self._tag_relocalized = False   # new stop: allow one re-localize again
        self._send_goal(self.current.stop.pose, self.current.name)
        self._enter(TourState.NAVIGATING)

    def _send_goal(self, pose: Pose2D, name: str) -> None:
        here = self.robot.pose()
        target = 'home' if name == 'home' else name
        if here is not None:
            distance = self.planner.distance_from_pose(here, target)
        elif self.current and name != 'home':
            distance = self.current.leg_distance
        else:
            distance = self.planner.distance(self._leg_from, target) \
                if self._leg_from != target else 0.0
        if not math.isfinite(distance):
            distance = 0.0
        self._leg_distance = distance
        self._leg_expected = self.planner.leg_time(distance)
        self._leg_timeout = (self.config.leg_timeout_factor * self._leg_expected +
                             self.config.leg_timeout_padding)
        self._leg_clock = 0.0
        self._last_step = self.robot.now()
        self.robot.navigate(pose)

    def _leg_done(self, target: str) -> None:
        if self._on_leg:
            self._on_leg(self._leg_from, target, self._leg_distance, self._leg_expected,
                         self._leg_clock)
        self._leg_from = target

    def _leg_failed(self, reason: str, target: str) -> bool:
        """Retry once; return False if out of retries."""
        if self._attempt < self.config.retries:
            self._attempt += 1
            self._event(f'{target}: {reason}, trying again')
            return True
        return False

    def _skip_current(self, reason: str) -> None:
        skipped = self.queue.pop(0)
        self.skipped.append((skipped.name, reason))
        self._event(f'Skipping {skipped.name}: {reason}')
        self._replan()
        self._go_next()

    def _return_home(self, announce: bool = True) -> None:
        if announce and self.config.goodbye_text:
            self.robot.say(self.config.goodbye_text)
        self.queue = []
        self._attempt = 0
        self._send_goal(self.planner.stops_file.home, 'home')
        self._enter(TourState.RETURNING)

    def _finish(self, result: str) -> None:
        minutes = self.elapsed() / 60.0
        self.last_result = (f'{result}: visited {len(self.visited)} '
                            f'({", ".join(self.visited) or "none"}), skipped '
                            f'{len(self.skipped)} in {minutes:.1f} min')
        self._event(self.last_result)
        visited, skipped, result_text = self.visited, self.skipped, self.last_result
        events = self.events
        self._reset()
        self.visited, self.skipped, self.last_result = visited, skipped, result_text
        self.events = events

    def _start_presentation(self) -> None:
        planned = self.current
        short = planned.short
        if self.config.late_short_scripts and not short and planned.stop.short_text:
            short = self._running_late()
            if short:
                self._event(f'{planned.name}: running late, using the short script')
        self._presenting_short = short
        self.robot.say(planned.stop.script(short))
        self._enter(TourState.PRESENTING)

    def _running_late(self) -> bool:
        """Return True if the long script here would push us past the time limit."""
        left = self.time_left()
        if left is None:
            return False
        rest = sum(p.leg_time + p.talk_time for p in self.queue[1:])
        rest += self.plan.return_time if self.plan else 0.0
        return self.current.stop.talk_seconds(False) + rest > left

    def _start_tag_check(self) -> None:
        self._spinning = False
        self._spun = 0.0
        self._enter(TourState.CHECKING_TAG)

    def _start_follower_check(self) -> None:
        self._last_prompt = None
        self._enter(TourState.CHECKING_FOLLOWER)

    # --------------------------------------------------------- main loop
    def step(self) -> None:
        """Advance the state machine; call this regularly."""
        now = self.robot.now()
        dt = 0.0 if self._last_step is None else max(0.0, now - self._last_step)
        self._last_step = now
        if self.state in (TourState.NAVIGATING, TourState.RETURNING) and \
                not self.robot.override_active():
            # The leg clock stops while the bump/teleop layer has the wheels.
            self._leg_clock += dt
        {
            TourState.IDLE: lambda: None,
            TourState.PAUSED: lambda: None,
            TourState.UNDOCKING: self._step_undocking,
            TourState.WAITING_FOR_NAVIGATION: self._step_waiting_for_navigation,
            TourState.NAVIGATING: self._step_navigating,
            TourState.CHECKING_TAG: self._step_tag,
            TourState.PRESENTING: self._step_presenting,
            TourState.CHECKING_FOLLOWER: self._step_follower,
            TourState.RETURNING: self._step_returning,
            TourState.DOCKING: self._step_docking,
        }[self.state]()

    def _step_undocking(self) -> None:
        status = self.robot.dock_status()
        timed_out = self.robot.now() - self._timer_start > self.config.undock_timeout
        awaiting_release = status == SUCCEEDED and self.robot.is_docked() is True
        if (status == ACTIVE or awaiting_release) and not timed_out:
            return
        if timed_out or status != SUCCEEDED:
            if status == ACTIVE:
                self.robot.cancel_undock()
            self._event('Could not undock')
            self.robot.say('Sorry, I could not get off my dock.')
            self._finish('Tour failed')
            return
        self._event('Undocked')
        if self.navigation_startup != SUCCEEDED or self.robot.pose() is None:
            if self._ending:
                self._finish('Tour ended after undocking')
            else:
                self._event('Waiting for localization and navigation before driving')
                self._enter(TourState.WAITING_FOR_NAVIGATION)
            return
        if self._ending:
            self._return_home(announce=False)
        else:
            self._go_next()

    def _step_waiting_for_navigation(self) -> None:
        if self.navigation_startup == FAILED:
            self._finish('Navigation startup failed')
        elif self.navigation_startup == SUCCEEDED and self.robot.pose() is not None:
            self._go_next()

    def _step_navigating(self) -> None:
        planned = self.current
        status = self.robot.nav_status()
        if status == SUCCEEDED:
            self._leg_done(planned.name)
            self._event(f'Arrived at {planned.name}')
            if self.config.tag_check and planned.stop.tag_id is not None:
                self._start_tag_check()
            else:
                self._start_presentation()
            return
        if status == ACTIVE and self._leg_clock <= self._leg_timeout:
            return
        if status == ACTIVE:
            self.robot.cancel_navigation()
            reason = 'timed out'
        else:
            reason = 'navigation failed'
        if self._leg_failed(reason, planned.name):
            self._send_goal(planned.stop.pose, planned.name)
        else:
            self._skip_current(reason)

    def _step_tag(self) -> None:
        planned = self.current
        if self.robot.tag_visible(planned.stop.tag_id):
            if self._spinning:
                self.robot.cancel_spin()
                self._spinning = False
            self._event(f'{planned.name}: saw tag {planned.stop.tag_id}')
            self._start_presentation()
            return
        now = self.robot.now()
        if self._spinning:
            if self.robot.spin_status() == ACTIVE:
                return
            self._spinning = False
            self._spun += self.config.tag_spin_step
            self._timer_start = now  # look again for tag_wait after each turn
            return
        if now - self._timer_start < self.config.tag_wait:
            return
        if self._spun < self.config.tag_spin_max - 1e-6:
            self.robot.start_spin(self.config.tag_spin_step)
            self._spinning = True
            return
        # A full turn and still no tag: re-localize and drive there once more.
        if not self._tag_relocalized:
            self._tag_relocalized = True
            self._event(f'{planned.name}: tag {planned.stop.tag_id} not found, re-localizing')
            self.robot.relocalize()
            self._send_goal(planned.stop.pose, planned.name)
            self._enter(TourState.NAVIGATING)
            return
        if self.config.skip_if_tag_missing:
            self._skip_current(f'tag {planned.stop.tag_id} not found')
        else:
            self._event(f'{planned.name}: tag never seen, presenting anyway')
            self._start_presentation()

    def _step_presenting(self) -> None:
        if self.robot.is_speaking():
            return
        done = self.queue.pop(0)
        self.visited.append(done.name)
        self._event(f'Presented {done.name}')
        if self.config.replan_every_stop:
            self._replan()
        if self.queue and self.config.follower_check:
            self._start_follower_check()
        else:
            self._go_next()

    def _step_follower(self) -> None:
        if self.robot.follower_distance() is not None:
            self._go_next()
            return
        now = self.robot.now()
        if now - self._timer_start > self.config.follower_max_wait:
            self._event('Nobody seen behind me, going on anyway')
            self._go_next()
            return
        if self._last_prompt is None or \
                now - self._last_prompt >= self.config.follower_prompt_interval:
            self._last_prompt = now
            self.robot.say(self.config.follow_prompt)

    def _step_returning(self) -> None:
        status = self.robot.nav_status()
        if status == SUCCEEDED:
            self._leg_done('home')
            if self.config.dock_at_end:
                self.robot.start_dock()
                self._enter(TourState.DOCKING)
            else:
                self._finish('Tour done')
            return
        if status == ACTIVE and self._leg_clock <= self._leg_timeout:
            return
        if status == ACTIVE:
            self.robot.cancel_navigation()
        if self._leg_failed('could not get home', 'home'):
            self._send_goal(self.planner.stops_file.home, 'home')
        else:
            self.robot.say('I could not get back to my dock. Please help me.')
            self._finish('Tour done, but the robot did not make it home')

    def _step_docking(self) -> None:
        status = self.robot.dock_status()
        timed_out = self.robot.now() - self._timer_start > self.config.dock_timeout
        if status == ACTIVE and not timed_out:
            return
        if status == SUCCEEDED or self.robot.is_docked():
            self._finish('Tour done')
        else:
            self._finish('Tour done, but docking failed')
