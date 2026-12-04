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

On hardware the Create 3 provides the bump reflex. A bounded Nav2 reverse
may pass during sustained bumper-only contact, and there is no extra
post-release backup. Nothing here imports ROS.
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


def contact_sensor_blocker(other_hazards, hazard_age: float, odom_age: float) -> Optional[str]:
    """Explain which sensor check prevents reversing during bumper contact."""
    if not 0 <= hazard_age < 0.5:
        return 'No fresh hazard report within 0.5 s. Check the hazard publication period.'
    if other_hazards:
        return f'Create 3 reports additional hazard types {sorted(other_hazards)}.'
    if not 0 <= odom_age < 0.5:
        return 'No fresh odometry within 0.5 s.'
    return None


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
    now: float = 0.0
    contact_reverse_allowed: bool = False


class NavBackupOnContact(Behavior):
    """Pass a bounded, collision-monitored reverse during a sustained front bump."""

    name = 'backup'

    def __init__(self, distance: float, speed: float):
        """Set maximum reverse distance and speed for one contact."""
        self._distance = distance
        self._speed = speed
        self._seen = None
        self._deadline = None
        self._origin = 0.0

    def compute(self, sensors: SafetySnapshot) -> Optional[MotionCommand]:
        """Leave the initial stop and any unsafe or stale command to HaltOnBump."""
        if not sensors.bumper_pressed:
            self._seen = None
            return None
        if sensors.bump_count != self._seen:
            self._seen = sensors.bump_count
            self._origin = sensors.odometer
            self._deadline = None
            return None
        nav = sensors.nav_command
        if (not sensors.contact_reverse_allowed or sensors.teleop_command is not None
                or nav is None or nav.linear >= 0 or nav.angular != 0 or self._speed <= 0):
            return None
        if self._deadline is None:
            self._deadline = sensors.now + 2 * self._distance / self._speed
        if sensors.now >= self._deadline or sensors.odometer - self._origin >= self._distance:
            return None
        return MotionCommand(max(nav.linear, -self._speed), 0.0)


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
        self._deadline = 0.0

    def compute(self, sensors: SensorSnapshot) -> Optional[MotionCommand]:
        """Back up after a new bump until ``distance`` has been covered."""
        count = getattr(sensors, 'bump_count', 0)
        odometer = getattr(sensors, 'odometer', 0.0)
        if count > self._seen:
            self._seen = count
            self._start = odometer
            if self._speed <= 0:
                self._start = None
                return None
            self._deadline = sensors.now + 2 * self._distance / self._speed
        if self._start is None:
            return None
        if odometer - self._start >= self._distance or sensors.now >= self._deadline:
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
                         rng: Optional[random.Random] = None,
                         base_bump_reflex: bool = False) -> PriorityArbiter:
    """Build the safety layer's arbiter, highest priority first."""
    behaviors: List[Behavior] = []
    if base_bump_reflex:
        behaviors.append(NavBackupOnContact(backup_distance, backup_speed))
    behaviors.extend([HaltOnBump(), KeyboardTeleop()])
    if not base_bump_reflex:
        behaviors.append(BackUpAfterBump(backup_distance, backup_speed))
    if escape_enabled:
        behaviors.append(EscapeWhileNavigating(turn_speed, escape_spread, rng))
    behaviors.append(NavPassThrough())
    return PriorityArbiter(behaviors)
