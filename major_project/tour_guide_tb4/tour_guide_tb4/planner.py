"""The tour planner: the deliberative (top) layer of the hybrid robot.

Given the map, the stops file and how much time the visitor has, the planner
decides which stops fit, the shortest order to visit them, and which scripts
(long or short) to use. It runs before the tour starts, after every stop, and
any time a stop fails. Plain Python with no ROS imports.

Steps (same as in our project report):

1. **Measure real distances.** Grow the walls and furniture by the robot's
   radius, then run Dijkstra from every stop. Distance / average speed plus a
   few seconds per leg for turning gives travel time.
2. **Find the best order.** Held-Karp for 12 stops or fewer, nearest
   neighbor + 2-opt past that (see :mod:`tour_guide_tb4.tsp`).
3. **Fit the time limit.** If driving + talking is over the limit, first
   switch the least important stops to their short scripts. If that is not
   enough, drop the stop with the lowest priority per second saved and
   re-solve. Required stops are never dropped.
4. **Recover.** The tour controller calls :meth:`TourPlanner.plan` again with
   the robot's current pose and only the time that is left.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence

from tour_guide_tb4 import tsp
from tour_guide_tb4.grid_map import GridMap
from tour_guide_tb4.stops import Pose2D, Stop, StopsFile


@dataclass(frozen=True)
class PlannedStop:
    """One stop in a plan, with the script choice and timing estimates."""

    stop: Stop
    short: bool
    leg_distance: float
    leg_time: float
    talk_time: float
    arrival: float  # seconds after the plan starts that we expect to get here

    @property
    def name(self) -> str:
        """Return the stop's name."""
        return self.stop.name


@dataclass
class TourPlan:
    """The output of the planner."""

    stops: List[PlannedStop]
    travel_time: float
    talk_time: float
    return_distance: float
    return_time: float
    time_limit: Optional[float]
    dropped: List[str] = field(default_factory=list)
    unreachable: List[str] = field(default_factory=list)

    @property
    def total_time(self) -> float:
        """Return driving + talking time, including the drive home."""
        return self.travel_time + self.talk_time

    @property
    def over_budget(self) -> bool:
        """Return True if even the required stops do not fit the time limit."""
        return self.time_limit is not None and self.total_time > self.time_limit + 1e-6

    @property
    def names(self) -> List[str]:
        """Return the stop names in visiting order."""
        return [p.name for p in self.stops]

    def summary(self) -> str:
        """Return a one-line human readable description of the plan."""
        parts = [f'{p.name}{" (short)" if p.short else ""}' for p in self.stops]
        text = f'{len(self.stops)} stops, {self.total_time / 60.0:.1f} min: ' + \
            (' -> '.join(parts) if parts else '(none)')
        if self.dropped:
            text += f' | dropped {", ".join(self.dropped)}'
        if self.unreachable:
            text += f' | unreachable {", ".join(self.unreachable)}'
        return text


class TourPlanner:
    """Plans tours on a fixed map."""

    def __init__(self, grid: GridMap, stops_file: StopsFile, robot_radius: float = 0.22,
                 speed: float = 0.2, turn_overhead: float = 5.0,
                 plan_resolution: float = 0.10, exact_limit: int = tsp.EXACT_LIMIT,
                 snap_radius: float = 0.75):
        """Inflate the map and run Dijkstra from home and from every stop.

        Args:
            grid: The raw map (walls, furniture, unknown space).
            stops_file: Home pose and stops.
            robot_radius: How much to grow obstacles by (m). TB4 is about
                0.17 m plus a little margin.
            speed: Average driving speed used for time estimates (m/s).
            turn_overhead: Extra seconds per leg for turning and settling.
            plan_resolution: Grid size used for Dijkstra (m). Coarser is faster.
            exact_limit: Most stops solved exactly with Held-Karp.
            snap_radius: How far a stop may be moved to the nearest free cell
                if it sits inside the grown obstacles (m).

        """
        if speed <= 0.0:
            raise ValueError('speed must be positive')
        self.speed = speed
        self.turn_overhead = turn_overhead
        self.exact_limit = exact_limit
        self.snap_radius = snap_radius
        self.stops_file = stops_file
        self.stops: Dict[str, Stop] = stops_file.by_name()
        factor = max(1, int(round(plan_resolution / grid.resolution)))
        self.grid = grid.inflated(robot_radius).downsampled(factor)
        self._fields: Dict[str, List[List[float]]] = {}
        self._cells = {}
        self._fields['__home__'] = self._field_for(stops_file.home)
        for stop in stops_file.stops:
            self._fields[stop.name] = self._field_for(stop.pose, key=stop.name)

    # ------------------------------------------------------------ distances
    def _snap(self, pose: Pose2D):
        cell = self.grid.world_to_cell(pose.x, pose.y)
        return self.grid.nearest_free(cell, self.snap_radius)

    def _field_for(self, pose: Pose2D, key: str = '__home__'):
        cell = self._snap(pose)
        self._cells[key] = cell
        if cell is None:
            return [[math.inf] * self.grid.width for _ in range(self.grid.height)]
        return self.grid.dijkstra(cell)

    def _lookup(self, target: str, pose: Pose2D) -> float:
        cell = self._snap(pose)
        if cell is None:
            return math.inf
        return self._fields[target][cell[1]][cell[0]]

    def distance(self, a: str, b: str) -> float:
        """Return how far (m) the robot drives between two stops (or ``'home'``)."""
        key_a = '__home__' if a == 'home' else a
        key_b = '__home__' if b == 'home' else b
        cell = self._cells[key_b]
        if cell is None:
            return math.inf
        return self._fields[key_a][cell[1]][cell[0]]

    def distance_from_pose(self, pose: Pose2D, target: str) -> float:
        """Return the driving distance (m) from any pose to a stop (or ``'home'``)."""
        return self._lookup('__home__' if target == 'home' else target, pose)

    def leg_time(self, distance: float) -> float:
        """Convert a driving distance into seconds (distance / speed + turning)."""
        if not math.isfinite(distance):
            return math.inf
        if distance < 0.05:
            return 0.0
        return distance / self.speed + self.turn_overhead

    def set_speed(self, speed: float) -> None:
        """Update the average speed, e.g. from logged leg times."""
        if speed > 0.0:
            self.speed = speed

    # --------------------------------------------------------------- planning
    def plan(self, stop_names: Optional[Sequence[str]] = None,
             time_limit: Optional[float] = None,
             start_pose: Optional[Pose2D] = None) -> TourPlan:
        """Plan a tour.

        Args:
            stop_names: Stops the visitor asked for; None means all of them.
            time_limit: Seconds available (driving + talking + the drive home).
                None means no limit.
            start_pose: Where the robot is now. None means home (before the tour).

        Returns:
            A :class:`TourPlan`.

        """
        if stop_names is None:
            stop_names = [s.name for s in self.stops_file.stops]
        unknown = [n for n in stop_names if n not in self.stops]
        if unknown:
            raise KeyError(f'unknown stop(s): {", ".join(unknown)}')
        from_home = start_pose is None
        start = self.stops_file.home if from_home else start_pose

        # Drop anything we cannot drive to (or back home from).
        candidates: List[str] = []
        unreachable: List[str] = []
        for name in dict.fromkeys(stop_names):  # keeps order, removes repeats
            there = self.distance_from_pose(start, name)
            back = self.distance(name, 'home')
            (candidates if math.isfinite(there) and math.isfinite(back)
             else unreachable).append(name)

        shorts: set = set()
        order = self._solve(candidates, start)
        total = self._total(order, shorts, start)
        if time_limit is None or total <= time_limit:
            return self._build(order, shorts, start, time_limit, [], unreachable)

        # 1) Short scripts first, least important stops first.
        for name in sorted(candidates, key=lambda n: self.stops[n].priority):
            if self.stops[name].short_text:
                shorts.add(name)
                total = self._total(order, shorts, start)
                if total <= time_limit:
                    return self._build(order, shorts, start, time_limit, [], unreachable)

        # 2) Drop stops: lowest priority per second saved goes first.
        dropped: List[str] = []
        while total > time_limit:
            droppable = [n for n in order if not self.stops[n].required]
            if not droppable:
                break  # only required stops left; report over_budget
            victim = min(droppable,
                         key=lambda n: self.stops[n].priority /
                         max(self._seconds_saved(order, n, shorts, start), 1e-6))
            dropped.append(victim)
            candidates.remove(victim)
            shorts.discard(victim)
            order = self._solve(candidates, start)
            total = self._total(order, shorts, start)

        # 3) Give long scripts back to the most important stops if time allows.
        for name in sorted(shorts, key=lambda n: -self.stops[n].priority):
            shorts.discard(name)
            if self._total(order, shorts, start) > time_limit:
                shorts.add(name)
        return self._build(order, shorts, start, time_limit, dropped, unreachable)

    def _solve(self, names: List[str], start: Pose2D) -> List[str]:
        """Return the best visiting order for ``names`` from ``start`` back home."""
        if not names:
            return []
        fixed = [n for n in names if self.stops[n].first]
        rest = [n for n in names if not self.stops[n].first]
        # Matrix layout: 0 = where we start, 1 = home, 2.. = stops.
        nodes = ['__start__', 'home'] + rest
        cost = [[0.0] * len(nodes) for _ in nodes]
        origin = fixed[0] if fixed else None
        for i, a in enumerate(nodes):
            for j, b in enumerate(nodes):
                if i == j or b == '__start__':
                    continue
                if a == '__start__':
                    d = (self.distance(origin, b) if origin
                         else self.distance_from_pose(start, b))
                else:
                    d = self.distance(a, b)
                cost[i][j] = self.leg_time(d)
        order, _ = tsp.best_order(cost, 0, 1, list(range(2, len(nodes))), self.exact_limit)
        return fixed + [nodes[k] for k in order]

    def _legs(self, order: List[str], start: Pose2D) -> List[float]:
        """Return the leg distances: start->first, ..., last->home."""
        if not order:
            return [self.distance_from_pose(start, 'home')]
        legs = [self.distance_from_pose(start, order[0])]
        legs += [self.distance(a, b) for a, b in zip(order, order[1:])]
        legs.append(self.distance(order[-1], 'home'))
        return legs

    def _total(self, order: List[str], shorts: set, start: Pose2D) -> float:
        travel = sum(self.leg_time(d) for d in self._legs(order, start))
        talk = sum(self.stops[n].talk_seconds(n in shorts) for n in order)
        return travel + talk

    def _seconds_saved(self, order: List[str], name: str, shorts: set,
                       start: Pose2D) -> float:
        without = [n for n in order if n != name]
        return self._total(order, shorts, start) - self._total(without, shorts, start)

    def _build(self, order: List[str], shorts: set, start: Pose2D,
               time_limit: Optional[float], dropped: List[str],
               unreachable: List[str]) -> TourPlan:
        legs = self._legs(order, start)
        planned = []
        clock = 0.0
        talk_total = 0.0
        for name, distance in zip(order, legs):
            stop = self.stops[name]
            short = name in shorts
            leg_time = self.leg_time(distance)
            clock += leg_time
            talk = stop.talk_seconds(short)
            planned.append(PlannedStop(stop, short, distance, leg_time, talk, clock))
            clock += talk
            talk_total += talk
        travel = sum(self.leg_time(d) for d in legs)
        return TourPlan(planned, travel, talk_total, legs[-1], self.leg_time(legs[-1]),
                        time_limit, dropped, unreachable)

    # ---------------------------------------------------------------- drawing
    def route_cells(self, plan: TourPlan, start_pose: Optional[Pose2D] = None):
        """Return the grid cells along the planned route, for drawing it."""
        start = self.stops_file.home if start_pose is None else start_pose
        targets = plan.names + ['home']
        cells = []
        here = self._snap(start)
        for target in targets:
            key = '__home__' if target == 'home' else target
            if here is not None:
                # The field is distance-to-target, so walking downhill leads there.
                cells.extend(self.grid.path_from_field(self._fields[key], here))
            here = self._cells[key]
        return cells
