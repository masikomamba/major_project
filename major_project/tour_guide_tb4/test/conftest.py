"""Shared test helpers: the package's real map and stops, and a fake robot.

The fake robot runs on a fake clock, so a whole 4-minute tour takes a
fraction of a second. It can be told that some stops are blocked (Nav2
fails), that some goals hang forever (to test timeouts), that it drives
slower than planned, and what the camera and lidar see.
"""

import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.dirname(HERE)
# Let the tests import both packages straight from the source tree.
sys.path.insert(0, PACKAGE)
sys.path.insert(0, os.path.join(os.path.dirname(PACKAGE), 'reactive_tb4'))

from tour_guide_tb4.grid_map import GridMap  # noqa: E402
from tour_guide_tb4.planner import TourPlanner  # noqa: E402
from tour_guide_tb4.stops import load_stops, speech_seconds  # noqa: E402
from tour_guide_tb4.tour_logic import (  # noqa: E402
    ACTIVE, FAILED, IDLE_STATUS, SUCCEEDED, TourRobot)

MAP_YAML = os.path.join(PACKAGE, 'maps', 'repf_b4.yaml')
STOPS_YAML = os.path.join(PACKAGE, 'config', 'stops.yaml')


class FakeRobot(TourRobot):
    """A pretend TurtleBot on a fake clock."""

    def __init__(self, stops_file, speed=0.2, slow=1.0):
        """Start docked at the dock pose."""
        self.t = 0.0
        self.stops_file = stops_file
        self._pose = stops_file.dock
        self.docked = True
        self.speed = speed
        self.slow = slow                 # >1 means driving takes longer than planned
        self.blocked = set()             # stop names Nav2 can never reach
        self.hang = set()                # stop names whose goal never finishes
        self.fail_once = set()           # stop names that fail only the first time
        self.goals = []                  # names of every goal sent, in order
        self._nav = IDLE_STATUS
        self._nav_target = None
        self._nav_done = math.inf
        self._nav_result = SUCCEEDED
        self.said = []
        self._speech_end = 0.0
        self._dock = IDLE_STATUS
        self._dock_done = math.inf
        self.undock_fails = False
        self.tag_after_spins = {}        # stop name -> spins needed before the tag shows
        self.tag_never = set()           # stop names whose tag never shows up
        self.spins = 0
        self._spin = IDLE_STATUS
        self._spin_done = math.inf
        self.relocalized = 0
        self.follower = 1.0              # distance to the visitor, None = nobody behind
        self.override = False

    # helpers -----------------------------------------------------------
    def name_at(self, pose):
        """Return the stop name at a pose ('home' for the home pose)."""
        if pose == self.stops_file.home:
            return 'home'
        for stop in self.stops_file.stops:
            if stop.pose == pose:
                return stop.name
        return '?'

    # TourRobot ---------------------------------------------------------
    def now(self):
        """Return the fake clock."""
        return self.t

    def pose(self):
        """Return where we are; None while docked, like before AMCL is ready."""
        return None if self.docked else self._pose

    def is_docked(self):
        """Return the dock state."""
        return self.docked

    def start_undock(self):
        """Undock in 5 s (or fail)."""
        self._dock = ACTIVE
        self._dock_done = self.t + 5.0
        self._undocking = True

    def start_dock(self):
        """Dock in 8 s."""
        self._dock = ACTIVE
        self._dock_done = self.t + 8.0
        self._undocking = False

    def dock_status(self):
        """Finish the dock/undock when its time comes."""
        if self._dock == ACTIVE and self.t >= self._dock_done:
            if self._undocking:
                if self.undock_fails:
                    self._dock = FAILED
                else:
                    self.docked = False
                    self._pose = self.stops_file.home
                    self._dock = SUCCEEDED
            else:
                self.docked = True
                self._pose = self.stops_file.dock
                self._dock = SUCCEEDED
        return self._dock

    def navigate(self, pose):
        """Start a fake drive: straight-line distance * 1.3 at our speed."""
        name = self.name_at(pose)
        self.goals.append(name)
        self._nav = ACTIVE
        self._nav_target = pose
        here = self._pose
        drive = 1.3 * here.distance_to(pose) / self.speed * self.slow + 3.0
        if name in self.hang:
            self._nav_done = math.inf
        elif name in self.blocked or name in self.fail_once:
            self.fail_once.discard(name)
            self._nav_done, self._nav_result = self.t + 6.0, FAILED
        else:
            self._nav_done, self._nav_result = self.t + drive, SUCCEEDED

    def cancel_navigation(self):
        """Cancel the drive where it is."""
        self._nav = IDLE_STATUS

    def nav_status(self):
        """Finish the drive when its time comes."""
        if self._nav == ACTIVE and self.t >= self._nav_done:
            self._nav = self._nav_result
            if self._nav == SUCCEEDED:
                self._pose = self._nav_target
        return self._nav

    def say(self, text):
        """Record what was said and how long it takes."""
        self.said.append(text)
        self._speech_end = self.t + speech_seconds(text)

    def stop_speaking(self):
        """Cut the speech off."""
        self._speech_end = self.t

    def is_speaking(self):
        """Return True until the speech time is up."""
        return self.t < self._speech_end

    def tag_visible(self, tag_id):
        """See the stop's tag after enough spins (or never)."""
        name = self.name_at(self._pose)
        if name in self.tag_never:
            return False
        return self.spins >= self.tag_after_spins.get(name, 0)

    def start_spin(self, angle):
        """Turn for 2 s."""
        self.spins += 1
        self._spin = ACTIVE
        self._spin_done = self.t + 2.0

    def spin_status(self):
        """Finish the turn when its time comes."""
        if self._spin == ACTIVE and self.t >= self._spin_done:
            self._spin = SUCCEEDED
        return self._spin

    def cancel_spin(self):
        """Stop turning."""
        self._spin = IDLE_STATUS

    def relocalize(self):
        """Count re-localization requests."""
        self.relocalized += 1

    def follower_distance(self):
        """Return how far back the visitor is."""
        return self.follower

    def override_active(self):
        """Return True while 'a human' has the wheels."""
        return self.override


def run(controller, robot, until=None, max_time=3000.0, dt=0.2):
    """Tick the controller on the fake clock until ``until()`` is true or it goes idle."""
    controller.step()
    while robot.t < max_time:
        robot.t += dt
        controller.step()
        if until is not None and until():
            return
        if until is None and not controller.active:
            return
    raise AssertionError(f'tour did not finish (state {controller.state})')


@pytest.fixture(scope='session')
def raw_map():
    """Return the package's REPF B4 map."""
    return GridMap.from_yaml(MAP_YAML)


@pytest.fixture(scope='session')
def stops_file():
    """Return the package's stops file."""
    return load_stops(STOPS_YAML)


@pytest.fixture(scope='session')
def planner(raw_map, stops_file):
    """Return a planner on the real map (Dijkstra is run once per test session)."""
    return TourPlanner(raw_map, stops_file)


@pytest.fixture
def robot(stops_file):
    """Return a fresh fake robot on its dock."""
    return FakeRobot(stops_file)
