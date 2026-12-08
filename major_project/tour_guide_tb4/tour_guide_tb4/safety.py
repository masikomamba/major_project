"""Final bumper and keyboard arbitration after Nav2 collision checking.

LiDAR steering runs upstream in obstacle_avoidance.
On hardware the Create 3 provides the bump reflex. A bounded Nav2 reverse
may pass during sustained bumper-only contact, and there is no extra
post-release backup. Nothing here imports ROS.
"""

from dataclasses import dataclass
from typing import List, Optional

from reactive_tb4.behaviors import (
    Behavior, HaltOnBump, KeyboardTeleop, MotionCommand, PriorityArbiter,
    SensorSnapshot)

#: Behaviors that mean "the safety layer or a human has the wheels, not Nav2".
OVERRIDE_BEHAVIORS = ('halt', 'teleop', 'backup')


class ReverseCommandTrace:
    """Summarize negative samples at each navigation stage during a reverse attempt."""

    def __init__(self):
        """Start with no active attempt."""
        self.samples = {}
        self.first = self.last = None

    def observe(self, topic, linear, now):
        """Record the strongest reverse and the number of negative commands."""
        if linear >= 0:
            return
        if self.first is None:
            self.first = now
        self.last = now
        peak, count = self.samples.get(topic, (0.0, 0))
        self.samples[topic] = min(peak, linear), count + 1

    def summary_if_quiet(self, now):
        """Report once after half a second without a negative command at any stage."""
        if self.last is None or now - self.last < 0.5:
            return None
        parts = []
        for topic in ('tour_cmd_vel', 'nav_cmd_vel', 'cmd_vel'):
            if topic in self.samples:
                peak, count = self.samples[topic]
                parts.append(f'{topic} {peak:.6f} m/s ({count} negative samples)')
            else:
                parts.append(f'{topic} no negative samples')
        message = f'Reverse command peaks over {self.last - self.first:.2f} s: ' + ', '.join(parts)
        self.samples.clear()
        self.first = self.last = None
        return message


def contact_sensor_blocker(other_hazards, hazard_age: float, odom_age: float) -> Optional[str]:
    """Explain which sensor check prevents reversing during bumper contact."""
    if not 0 <= hazard_age < 0.5:
        return 'No fresh hazard report within 0.5 s. Check the hazard publication period.'
    if other_hazards:
        return f'Create 3 reports additional hazard types {sorted(other_hazards)}.'
    if not 0 <= odom_age < 0.5:
        return 'No fresh odometry within 0.5 s.'
    return None


def needs_bumper_backup(held_seconds, behavior, sensor_blocker, teleop, reverse_requested):
    """Give the native reflex the first 0.35 s and yield to an existing reverse."""
    return (held_seconds >= 0.35 and behavior == 'halt' and sensor_blocker is None
            and teleop is None and not reverse_requested)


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


class NavPassThrough(Behavior):
    """Lowest priority: pass Nav2's command through while it is fresh."""

    name = 'nav'

    def compute(self, sensors: SensorSnapshot) -> Optional[MotionCommand]:
        """Return Nav2's command, or None if Nav2 is quiet."""
        return getattr(sensors, 'nav_command', None)


def build_safety_arbiter(backup_distance: float = 0.15, backup_speed: float = 0.1,
                         base_bump_reflex: bool = False) -> PriorityArbiter:
    """Build the safety layer's arbiter, highest priority first."""
    behaviors: List[Behavior] = []
    if base_bump_reflex:
        behaviors.append(NavBackupOnContact(backup_distance, backup_speed))
    behaviors.extend([HaltOnBump(), KeyboardTeleop()])
    if not base_bump_reflex:
        behaviors.append(BackUpAfterBump(backup_distance, backup_speed))
    behaviors.append(NavPassThrough())
    return PriorityArbiter(behaviors)
