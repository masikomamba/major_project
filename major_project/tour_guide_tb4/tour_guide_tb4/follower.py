"""Is the visitor still following? Look for a person-sized blob behind the robot.

Before the robot leaves a stop it checks the lidar scan behind it. If it sees
something person-sized (legs or a body) within about 2 m, someone is there.
If not, the tour controller says "Please follow me" and waits a bit.

Walls also show up behind the robot, so we split the rear points into
clusters and only count clusters that are about as wide as a person. Nothing
here imports ROS.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

from reactive_tb4.geometry_utils import normalize_angle


@dataclass(frozen=True)
class FollowerParams:
    """Tuning for the follower check (meters / radians)."""

    rear_half_angle: float = math.radians(50.0)   # look within +/- this of straight back
    max_distance: float = 2.0                      # "within about 2 m"
    min_width: float = 0.05                        # one leg is about 10 cm
    max_width: float = 0.9                         # wider than this is a wall or a table
    jump: float = 0.15                             # range jump that starts a new cluster
    min_points: int = 3


def rear_clusters(ranges: Sequence[float], angle_min: float, angle_increment: float,
                  range_min: float, range_max: float, laser_yaw: float,
                  params: FollowerParams = FollowerParams()
                  ) -> List[List[Tuple[float, float]]]:
    """Return clusters of (x, y) points behind the robot, in the robot frame."""
    beams = []
    for i, reading in enumerate(ranges):
        if not math.isfinite(reading) or reading < range_min or reading > range_max:
            continue
        if reading > params.max_distance:
            continue
        angle = normalize_angle(angle_min + i * angle_increment + laser_yaw)
        offset = normalize_angle(angle - math.pi)   # 0 = straight behind
        if abs(offset) <= params.rear_half_angle:
            beams.append((offset, reading, angle))
    beams.sort()
    clusters: List[List[Tuple[float, float]]] = []
    previous = None
    for offset, reading, angle in beams:
        point = (reading * math.cos(angle), reading * math.sin(angle))
        new_cluster = (previous is None or
                       offset - previous[0] > 2.5 * abs(angle_increment) or
                       abs(reading - previous[1]) > params.jump)
        if new_cluster:
            clusters.append([])
        clusters[-1].append(point)
        previous = (offset, reading)
    return clusters


def nearest_follower(ranges: Sequence[float], angle_min: float, angle_increment: float,
                     range_min: float, range_max: float, laser_yaw: float,
                     params: FollowerParams = FollowerParams()) -> Optional[float]:
    """Return the distance to the closest person-sized cluster behind the robot, or None."""
    best = None
    for cluster in rear_clusters(ranges, angle_min, angle_increment, range_min,
                                 range_max, laser_yaw, params):
        if len(cluster) < params.min_points:
            continue
        width = math.dist(cluster[0], cluster[-1])
        if not params.min_width <= width <= params.max_width:
            continue
        distance = min(math.hypot(x, y) for x, y in cluster)
        if best is None or distance < best:
            best = distance
    return best
