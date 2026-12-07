"""Select a short-range steering command before Nav2's collision monitor."""

from dataclasses import dataclass
import math

from reactive_tb4.behaviors import STOP, MotionCommand
from reactive_tb4.perception import FrontObstacleReport


@dataclass(frozen=True)
class FrontScan:
    """Front-sector clearances and nearby scan endpoints in the base frame."""

    front: FrontObstacleReport
    points: tuple


def project_front(scan, transform, radius, half_angle, trigger, release):
    """Project the scan using its mounting pose. Require observations on both sides."""
    if not (math.isfinite(scan.angle_min) and math.isfinite(scan.angle_increment)
            and scan.angle_increment != 0 and 0 <= scan.range_min < scan.range_max):
        return None
    q = transform.rotation
    origin = transform.translation
    # First two columns of the laser-to-base rotation, projected onto the floor.
    xx, xy = 1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w)
    yx, yy = 2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2)
    observed = [False, False]
    nearest = [math.inf, math.inf]
    points = []
    for i, distance in enumerate(scan.ranges):
        if distance <= 0 or (distance != math.inf
                             and not scan.range_min <= distance <= scan.range_max):
            continue
        angle = scan.angle_min + i * scan.angle_increment
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = xx * c + xy * s, yx * c + yy * s
        if abs(math.atan2(dy, dx)) <= half_angle:
            observed[dy < 0] = True
        if not math.isfinite(distance):
            continue
        x, y = origin.x + dx * distance, origin.y + dy * distance
        if abs(math.atan2(y, x)) > half_angle:
            continue
        clearance = max(0.0, math.hypot(x, y) - radius)
        side = int(y < 0)
        nearest[side] = min(nearest[side], clearance)
        if clearance <= release:
            points.append((x, y))
    if not all(observed):
        return None
    return FrontScan(FrontObstacleReport(*nearest, trigger, 0.0), tuple(points))


def intersects_path(points, nav, distance, radius):
    """Sweep the robot's circular footprint along the commanded differential-drive arc."""
    steps = max(1, math.ceil(distance / 0.02))
    curvature = nav.angular / nav.linear
    # Half a sample interval covers the space between successive footprint centers.
    padded_radius = radius + distance / (2 * steps)
    for step in range(steps + 1):
        travel = distance * step / steps
        angle = travel * curvature
        if abs(curvature) < 1e-6:
            x, y = travel, 0.0
        else:
            x, y = math.sin(angle) / curvature, (1 - math.cos(angle)) / curvature
        if any((px - x)**2 + (py - y)**2 <= padded_radius**2 for px, py in points):
            return True
    return False


class ObstacleAvoidance:
    """Pass clear Nav2 commands, turn away from one side, or hold for replanning."""

    def __init__(self, radius=0.175, trigger=0.30, release=0.38, turn_speed=0.6):
        """Set body radius, entry/release clearances and turn speed in SI units."""
        if not (0 < trigger < release and 0 < radius and 0 < turn_speed):
            raise ValueError('Require 0 < trigger < release and positive radius and turn speed')
        self.radius, self.trigger, self.release = radius, trigger, release
        self.turn_speed = turn_speed
        self.reset()

    def reset(self):
        """Release steering and start the next obstacle encounter with a fresh turn budget."""
        self.active = False
        self.turn_started = None

    def select(self, nav, scan, now):
        """Evaluate one incoming command. Never initiate motion without a Nav2 command."""
        if nav.linear < 0 or nav == STOP:
            self.reset()
            return 'nav', nav
        if scan is None:
            return 'scan unavailable', STOP
        limit = self.release if self.active else self.trigger
        left = scan.front.left_clearance < limit
        right = scan.front.right_clearance < limit
        if nav.linear == 0:
            # Honor a Nav2 heading change unless neither front side has space.
            if left and right:
                self.active = True
                return 'blocked', STOP
            self.reset()
            return 'nav', nav
        if not (left or right) or not intersects_path(scan.points, nav, limit, self.radius):
            self.reset()
            return 'nav', nav
        self.active = True
        if left and right:
            return 'blocked', STOP
        if self.turn_started is None:
            self.turn_started = now
        # Give Nav2 recovery control if this correction fails to open the path.
        if now - self.turn_started >= 2.0:
            return 'blocked', STOP
        if left:
            return 'avoid right', MotionCommand(0.0, -self.turn_speed)
        return 'avoid left', MotionCommand(0.0, self.turn_speed)
