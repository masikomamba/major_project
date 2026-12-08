"""Select a short-range steering command before Nav2's collision monitor."""

from bisect import bisect_left, bisect_right
from dataclasses import dataclass
import math

from reactive_tb4.behaviors import STOP, MotionCommand
from reactive_tb4.perception import FrontObstacleReport


@dataclass(frozen=True)
class FrontScan:
    """Front-sector clearances and nearby scan endpoints in the base frame."""

    front: FrontObstacleReport
    points: tuple
    headings: tuple  # feasible left/right bearings, in order of increasing turn


def _gap_headings(rays, points, origin, nearest, width_radius, travel):
    """Find bearings with a continuous observed opening and a clear swept footprint."""
    # Compare the physical opening at the near obstacle, not just the angular
    # width at the distant waypoint. Two slits separated by a post never merge.
    if nearest <= width_radius:
        return ()
    gate = math.sqrt(nearest**2 - width_radius**2)
    if len(rays) < 2:
        return ()
    rays.sort()
    angles = [angle for angle, _ in rays]
    # Use the shorter of the two observations throughout each beam interval.
    # Invalid returns and unsampled angular gaps cannot establish free space.
    depths = [min(r1, r2) * math.cos((a2 - a1) / 2) if a2 - a1 <= math.radians(3) else 0.0
              for (a1, r1), (a2, r2) in zip(rays, rays[1:])]
    end = travel + width_radius
    slices = max(1, math.ceil((end - gate) / 0.15))
    distances = [gate + (end - gate) * i / slices for i in range(slices + 1)]

    headings = []
    for degrees in range(5, 66, 5):
        for sign in (1, -1):
            angle = math.radians(sign * degrees)
            c, s = math.cos(angle), math.sin(angle)
            if not _observed_corridor(angles, depths, origin, c, s, width_radius, distances):
                continue
            # Catch off-axis returns before the gate, including mounting offsets.
            for x, y in points:
                along = max(0.0, min(travel, x * c + y * s))
                if (x - along * c)**2 + (y - along * s)**2 <= width_radius**2:
                    break
            else:
                headings.append(angle)
    return tuple(headings)


def _observed_corridor(angles, depths, origin, c, s, width_radius, distances):
    """Require continuous scan coverage to the farthest corner of each short section."""
    previous = None
    for d in distances:
        corners = [(d * c - offset * s - origin.x, d * s + offset * c - origin.y)
                   for offset in (-width_radius, width_radius)]
        edge = [(math.atan2(y, x), math.hypot(x, y)) for x, y in corners]
        if previous is not None:
            quad = previous + edge
            lo = min(a for a, _ in quad)
            hi = max(a for a, _ in quad)
            if lo < angles[0] or hi > angles[-1]:
                return False
            first = bisect_right(angles, lo) - 1
            last = bisect_left(angles, hi)
            if first >= last or min(depths[first:last]) < max(r for _, r in quad):
                return False
        previous = edge
    return True


def project_front(scan, transform, radius, half_angle, trigger, release,
                  detour_distance=0.85, gap_margin=0.03):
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
    rays = []
    width_radius = radius + gap_margin
    far = math.hypot(detour_distance + width_radius, width_radius)
    for i, distance in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = xx * c + xy * s, yx * c + yy * s
        bearing = math.atan2(dy, dx)
        valid = distance == math.inf or (distance > 0 and
                                         scan.range_min <= distance <= scan.range_max)
        if abs(bearing) <= math.pi / 2:
            depth = min(distance, scan.range_max) * math.hypot(dx, dy)
            rays.append((bearing, depth if valid else 0.0))
        if not valid:
            continue
        if abs(bearing) <= half_angle:
            observed[dy < 0] = True
        if not math.isfinite(distance):
            continue
        x, y = origin.x + dx * distance, origin.y + dy * distance
        radial = math.hypot(x, y)
        if radial <= max(far, release + radius):
            points.append((x, y))
        if abs(math.atan2(y, x)) > half_angle:
            continue
        clearance = max(0.0, radial - radius)
        side = int(y < 0)
        nearest[side] = min(nearest[side], clearance)
    if not all(observed):
        return None
    headings = ()
    if min(nearest) <= release:
        headings = _gap_headings(rays, points, origin, radius + min(nearest),
                                 width_radius, detour_distance)
    return FrontScan(FrontObstacleReport(*nearest, trigger, 0.0), tuple(points), headings)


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
        self.heading = None
        self.block_reason = None

    def select(self, nav, scan, now):
        """Evaluate one incoming command. Never initiate motion without a Nav2 command."""
        self.block_reason = None
        if nav.linear < 0 or nav == STOP:
            self.reset()
            return 'nav', nav
        if scan is None:
            self.heading = None
            return 'scan unavailable', STOP
        limit = self.release if self.active else self.trigger
        left = scan.front.left_clearance < limit
        right = scan.front.right_clearance < limit
        if nav.linear == 0:
            if left and right and not any(h * nav.angular > 0 for h in scan.headings):
                self.active = True
                # Nav2 can be turning back to a stale path. Offer the other
                # observed opening to the planner while holding this command.
                self.heading = next(iter(scan.headings), None)
                self.block_reason = 'no observed robot-width detour'
                if self.heading is not None:
                    self.block_reason = 'opening is on the opposite side of the requested turn'
                return 'blocked', STOP
            self.reset()
            return 'nav', nav
        if not (left or right) or not intersects_path(scan.points, nav, limit, self.radius):
            self.reset()
            return 'nav', nav
        self.active = True
        if not scan.headings:
            self.heading = None
            self.block_reason = 'no observed robot-width detour'
            return 'blocked', STOP
        preferred = self.heading
        if preferred is None:
            preferred = nav.angular if left == right else (-1 if left else 1)
        if not preferred:
            preferred = -1 if scan.front.left_clearance < scan.front.right_clearance else 1
        self.heading = next((h for h in scan.headings if h * preferred > 0), scan.headings[0])
        if self.turn_started is None:
            self.turn_started = now
        # Give Nav2 recovery control if this correction fails to open the path.
        if now - self.turn_started >= 2.0:
            self.block_reason = 'two-second turn allowance reached'
            return 'blocked', STOP
        if self.heading < 0:
            return 'avoid right', MotionCommand(0.0, -self.turn_speed)
        return 'avoid left', MotionCommand(0.0, self.turn_speed)
