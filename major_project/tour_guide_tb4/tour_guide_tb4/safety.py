"""The bottom (reactive) layer: Project 1 behaviors sitting under Nav2.

Nav2 drives the robot between stops, but its velocity commands go through
this layer before they reach the wheels. It is the same priority arbiter as
Project 1, and four of the behaviors are reused straight from
:mod:`reactive_tb4.behaviors`:

1. ``HaltOnBump``        (Project 1) stop while the bumper is pressed
2. ``KeyboardTeleop``    (Project 1) a held key beats the tour; let go to hand back
3. :class:`BackUpAfterBump` (new)   after a bump, back up a little (fixed action pattern)
4. ``EscapeSymmetric``   (Project 1) turn around if boxed in, very close in front,
   only while Nav2 is driving (:class:`EscapeWhileNavigating`)
5. :class:`NavPassThrough`  (new)   otherwise pass Nav2's command through

If the bumper hits something, layers 1 and 3 stop and back the robot up
before the planner even knows anything happened. Nothing here imports ROS.
"""

from dataclasses import dataclass
import math
import random
from typing import List, Optional

from reactive_tb4.behaviors import (
    Behavior, EscapeSymmetric, HaltOnBump, KeyboardTeleop, MotionCommand, PriorityArbiter,
    SensorSnapshot)

#: Behaviors that mean "the safety layer or a human has the wheels, not Nav2".
OVERRIDE_BEHAVIORS = ('halt', 'teleop', 'backup', 'escape')


@dataclass(frozen=True)
class SafetySnapshot(SensorSnapshot):
    """Project 1's sensor snapshot plus what the safety layer needs on top.

    Attributes:
        nav_command: Nav2's latest velocity command, or None if it is stale.
        bump_count: Goes up by one every time a new bump starts.
        odometer: Total distance driven in any direction (m).

    """

    nav_command: Optional[MotionCommand] = None
    bump_count: int = 0
    odometer: float = 0.0


class BackUpAfterBump(Behavior):
    """Back straight up a set distance after each bump (a fixed action pattern).

    ``HaltOnBump`` is higher priority, so this only runs once the bumper is
    released. It notices the bump from ``bump_count`` going up.
    """

    name = 'backup'

    def __init__(self, distance: float = 0.15, speed: float = 0.1):
        """Set how far (m) and how fast (m/s) to back up."""
        self._distance = distance
        self._speed = speed
        self._seen = 0
        self._start: Optional[float] = None

    def compute(self, sensors: SensorSnapshot) -> Optional[MotionCommand]:
        """Back up after a new bump until ``distance`` has been covered."""
        count = getattr(sensors, 'bump_count', 0)
        odometer = getattr(sensors, 'odometer', 0.0)
        if count > self._seen:
            self._seen = count
            self._start = odometer
        if self._start is None:
            return None
        if odometer - self._start >= self._distance:
            self._start = None
            return None
        return MotionCommand(-self._speed, 0.0)

    def on_suppressed(self) -> None:
        """Abandon the back-up if a human or a new bump takes over."""
        self._start = None


class EscapeWhileNavigating(EscapeSymmetric):
    """Project 1's escape, but only while Nav2 is driving.

    A visitor standing close in front while the robot is presenting should
    not make it spin around, so the escape can only start when Nav2 has sent
    a forward command recently. A new stop, rotation or reverse command
    cancels the escape so Nav2 can carry out its recovery.
    """

    def compute(self, sensors: SensorSnapshot) -> Optional[MotionCommand]:
        """Run the Project 1 escape only while navigating (or mid-turn)."""
        nav = getattr(sensors, 'nav_command', None)
        if nav is not None and nav.linear <= 0.0:
            self._tracker.cancel()
            return None
        if nav is None and not self._tracker.active:
            return None
        return super().compute(sensors)


class NavPassThrough(Behavior):
    """Lowest priority: pass Nav2's command through while it is fresh."""

    name = 'nav'

    def compute(self, sensors: SensorSnapshot) -> Optional[MotionCommand]:
        """Return Nav2's command, or None if Nav2 is quiet."""
        return getattr(sensors, 'nav_command', None)


def build_safety_arbiter(turn_speed: float = 1.0,
                         escape_spread: float = math.radians(30.0),
                         backup_distance: float = 0.15, backup_speed: float = 0.1,
                         escape_enabled: bool = True,
                         rng: Optional[random.Random] = None) -> PriorityArbiter:
    """Build the safety layer's arbiter, highest priority first."""
    behaviors: List[Behavior] = [
        HaltOnBump(),
        KeyboardTeleop(),
        BackUpAfterBump(backup_distance, backup_speed),
    ]
    if escape_enabled:
        behaviors.append(EscapeWhileNavigating(turn_speed, escape_spread, rng))
    behaviors.append(NavPassThrough())
    return PriorityArbiter(behaviors)
