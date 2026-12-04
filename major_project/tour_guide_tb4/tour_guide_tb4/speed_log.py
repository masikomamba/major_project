"""Log real leg times and turn them into a better speed estimate.

The planner starts with a guess of 0.2 m/s. Every time the robot finishes a
leg, the tour controller appends a row here: where it drove from and to, how
long the planned path was, how long we expected it to take, and how long it
really took. Once there are enough legs, the planner can use the measured
average speed instead of the guess.

Show a summary with::

    ros2 run tour_guide_tb4 leg_stats            # reads ~/.ros/tour_guide_legs.csv

Nothing here imports ROS.
"""

import argparse
import csv
from dataclasses import dataclass
import os
from typing import List, Optional

DEFAULT_PATH = os.path.join(os.path.expanduser('~'), '.ros', 'tour_guide_legs.csv')
FIELDS = ['stamp', 'source', 'from', 'to', 'distance', 'planned_time', 'actual_time']


@dataclass(frozen=True)
class Leg:
    """One finished leg of a tour."""

    stamp: float
    source: str     # "sim" or "real"
    start: str
    end: str
    distance: float
    planned_time: float
    actual_time: float


def append_leg(path: str, leg: Leg) -> None:
    """Add one leg to the CSV file, writing the header if the file is new."""
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    new_file = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(FIELDS)
        writer.writerow([f'{leg.stamp:.1f}', leg.source, leg.start, leg.end,
                         f'{leg.distance:.3f}', f'{leg.planned_time:.2f}',
                         f'{leg.actual_time:.2f}'])


def load_legs(path: str, source: Optional[str] = None) -> List[Leg]:
    """Read every leg (optionally only "sim" or "real" ones) from the CSV file."""
    if not os.path.exists(path):
        return []
    legs = []
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            try:
                leg = Leg(float(row['stamp']), row['source'], row['from'], row['to'],
                          float(row['distance']), float(row['planned_time']),
                          float(row['actual_time']))
            except (KeyError, ValueError):
                continue  # skip a damaged line instead of failing the whole tour
            if source is None or leg.source == source:
                legs.append(leg)
    return legs


def estimate_speed(legs: List[Leg], turn_overhead: float, min_legs: int = 5,
                   min_speed: float = 0.05, max_speed: float = 0.31) -> Optional[float]:
    """Return the average driving speed from logged legs, or None if too few.

    Each leg's turning overhead is taken off its time first, so this matches
    how the planner uses the number (distance / speed + overhead).
    """
    usable = [leg for leg in legs if leg.distance > 0.2 and leg.actual_time > 0.0]
    if len(usable) < min_legs:
        return None
    distance = sum(leg.distance for leg in usable)
    driving = sum(max(leg.actual_time - turn_overhead, 0.5) for leg in usable)
    return min(max(distance / driving, min_speed), max_speed)


def main(argv=None) -> None:
    """Print a summary of the logged legs."""
    parser = argparse.ArgumentParser(description='Summarize logged tour leg times.')
    parser.add_argument('path', nargs='?', default=DEFAULT_PATH)
    parser.add_argument('--source', choices=['sim', 'real'], default=None)
    parser.add_argument('--turn-overhead', type=float, default=5.0)
    args = parser.parse_args(argv)
    legs = load_legs(args.path, args.source)
    if not legs:
        print(f'no legs logged in {args.path}')
        return
    late = sum(1 for leg in legs if leg.actual_time > leg.planned_time)
    print(f'{len(legs)} legs, {late} slower than planned')
    for leg in legs[-10:]:
        print(f'  {leg.start:>18} -> {leg.end:<18} {leg.distance:5.2f} m  '
              f'planned {leg.planned_time:5.1f} s  actual {leg.actual_time:5.1f} s')
    speed = estimate_speed(legs, args.turn_overhead)
    if speed is None:
        print('not enough legs yet for a speed estimate')
    else:
        print(f'measured average speed: {speed:.3f} m/s')


if __name__ == '__main__':
    main()
