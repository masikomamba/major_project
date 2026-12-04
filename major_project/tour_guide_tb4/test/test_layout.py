"""The layout file makes a Gazebo world and a Nav2 map that line up."""

import os
import re

from conftest import MAP_YAML, PACKAGE

from tour_guide_tb4.grid_map import GridMap, read_pgm, write_pgm
from tour_guide_tb4.layout import build_map, build_sdf, load_layout

LAYOUT = os.path.join(PACKAGE, 'config', 'b4_layout.yaml')


def test_committed_world_and_map_match_the_layout():
    layout = load_layout(LAYOUT)
    with open(os.path.join(PACKAGE, 'worlds', 'repf_b4.sdf')) as f:
        assert f.read() == build_sdf(layout), 'run python3 -m tour_guide_tb4.layout'
    width, height, _, pixels = build_map(layout)
    w, h, _, saved = read_pgm(os.path.join(PACKAGE, 'maps', 'repf_b4.pgm'))
    assert (w, h) == (width, height)
    assert saved == pixels, 'run python3 -m tour_guide_tb4.layout'


def test_every_world_box_is_on_the_map(raw_map):
    layout = load_layout(LAYOUT)
    for rect in layout.rects:
        cell = raw_map.world_to_cell(rect.cx, rect.cy)
        assert not raw_map.is_free(cell), rect.name
    sdf = build_sdf(layout)
    assert len(re.findall(r"<model name='", sdf)) == 1 + sum(r.in_world for r in layout.rects)


def test_stops_home_and_dock_area_are_free(raw_map, stops_file):
    for stop in stops_file.stops:
        assert raw_map.is_free(raw_map.world_to_cell(stop.pose.x, stop.pose.y)), stop.name
    home = stops_file.home
    assert raw_map.is_free(raw_map.world_to_cell(home.x, home.y))


def test_pgm_round_trip(tmp_path):
    path = str(tmp_path / 'tiny.pgm')
    write_pgm(path, 3, 2, [0, 254, 205, 254, 254, 0])
    assert read_pgm(path) == (3, 2, 255, [0, 254, 205, 254, 254, 0])
    with open(tmp_path / 'tiny.yaml', 'w') as f:
        f.write('image: tiny.pgm\nresolution: 1.0\norigin: [0, 0, 0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    grid = GridMap.from_yaml(str(tmp_path / 'tiny.yaml'))
    # Bottom row (y = 0) is the LAST line of the file; unknown (205) counts as blocked.
    assert [grid.is_free((x, 0)) for x in range(3)] == [True, True, False]
    assert [grid.is_free((x, 1)) for x in range(3)] == [False, True, False]


def test_map_yaml_points_at_the_pgm():
    with open(MAP_YAML) as f:
        assert 'image: repf_b4.pgm' in f.read()
