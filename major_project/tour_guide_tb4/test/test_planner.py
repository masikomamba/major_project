"""Planner tests: real distances, best order, fitting the time limit, replanning."""

import itertools
import math
import random

from tour_guide_tb4 import tsp
from tour_guide_tb4.grid_map import GridMap
from tour_guide_tb4.planner import TourPlanner
from tour_guide_tb4.stops import parse_stops, Pose2D


def test_distances_go_around_obstacles(planner):
    # The divider board sits between these two stops' straight line... and the
    # route home from the workbench has to go around the center table.
    for a, b in [('turtlebot_fleet', 'workbench'), ('workbench', 'home')]:
        pa = planner.stops[a].pose if a != 'home' else planner.stops_file.home
        pb = planner.stops[b].pose if b != 'home' else planner.stops_file.home
        driving = planner.distance(a, b)
        assert math.isfinite(driving)
        assert driving >= pa.distance_to(pb) - 0.15


def test_distance_matrix_is_symmetric(planner):
    names = list(planner.stops)
    for a, b in itertools.combinations(names, 2):
        assert abs(planner.distance(a, b) - planner.distance(b, a)) < 0.25


def test_full_tour_is_about_4_4_minutes(planner):
    plan = planner.plan()
    assert len(plan.stops) == 6
    assert plan.names[0] == 'welcome'
    assert 4.2 <= plan.total_time / 60.0 <= 4.6
    assert not plan.dropped and not plan.over_budget


def test_held_karp_matches_brute_force():
    rng = random.Random(4)
    for n in range(1, 7):
        points = [(rng.uniform(0, 10), rng.uniform(0, 10)) for _ in range(n + 2)]
        cost = [[math.dist(p, q) for q in points] for p in points]
        nodes = list(range(2, n + 2))
        order, total = tsp.held_karp(cost, 0, 1, nodes)
        best = min(tsp.path_cost(cost, 0, perm, 1) for perm in itertools.permutations(nodes))
        assert abs(total - best) < 1e-9
        assert abs(tsp.path_cost(cost, 0, order, 1) - total) < 1e-9


def test_big_tours_use_nearest_neighbor_and_two_opt():
    rng = random.Random(7)
    points = [(rng.uniform(0, 20), rng.uniform(0, 20)) for _ in range(17)]
    cost = [[math.dist(p, q) for q in points] for p in points]
    nodes = list(range(1, 17))
    order, total = tsp.best_order(cost, 0, 0, nodes)
    assert sorted(order) == nodes
    greedy = tsp.path_cost(cost, 0, tsp.nearest_neighbor(cost, 0, nodes), 0)
    assert total <= greedy + 1e-9


def test_short_scripts_come_before_dropping_stops(planner):
    full = planner.plan().total_time
    plan = planner.plan(time_limit=full - 10.0)
    assert len(plan.stops) == 6
    assert any(p.short for p in plan.stops)
    assert plan.total_time <= full - 10.0


def test_time_limit_drops_least_important_stops_first(planner):
    plan = planner.plan(time_limit=120.0)
    assert plan.total_time <= 120.0
    assert 'welcome' in plan.names
    assert 'lab_corner' in plan.dropped      # priority 4
    assert 'turtlebot_fleet' not in plan.dropped or 'workbench' in plan.dropped


def test_required_stop_never_dropped_even_if_over_budget(planner):
    plan = planner.plan(time_limit=5.0)
    assert plan.names == ['welcome']
    assert plan.over_budget


def test_replan_from_current_pose_with_time_left(planner):
    here = planner.stops['project_showcase'].pose
    plan = planner.plan(['poster_boards', 'lab_corner', 'turtlebot_fleet'], 200.0, here)
    assert plan.names[0] == 'poster_boards'   # the closest one to the showcase
    assert plan.total_time <= 200.0


def test_unreachable_stop_is_reported():
    # A 4 m x 2 m room cut in half by a wall: the stop on the far side can't be reached.
    res = 0.1
    width, height = 40, 20
    blocked = [[ix in (0, width - 1) or iy in (0, height - 1) or ix == 20
                for ix in range(width)] for iy in range(height)]
    grid = GridMap(width, height, res, (0.0, 0.0), blocked)
    stops = parse_stops({
        'home': {'x': 0.5, 'y': 1.0},
        'stops': {'near': {'x': 1.5, 'y': 1.0, 'text': 'hi'},
                  'far': {'x': 3.0, 'y': 1.0, 'text': 'hi'}}})
    plan = TourPlanner(grid, stops, robot_radius=0.1).plan()
    assert plan.names == ['near']
    assert plan.unreachable == ['far']


def test_stop_inside_inflated_area_is_snapped(planner):
    # A pose right next to the welcome board is still plannable.
    pose = Pose2D(8.2, 2.8)
    assert math.isfinite(planner.distance_from_pose(pose, 'home'))
