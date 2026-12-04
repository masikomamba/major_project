"""One layout file -> both the Gazebo world and the matching Nav2 map.

We describe REPF B4 once in ``config/b4_layout.yaml`` (walls, cardboard
boards, tables, where the dock is) and this module writes:

* ``worlds/repf_b4.sdf`` for Gazebo, and
* ``maps/repf_b4.pgm`` + ``maps/repf_b4.yaml`` for Nav2 / AMCL / the planner.

Because both come from the same numbers, the map always lines up with the
simulated room. Run it from the package's source folder after changing the
layout, then rebuild with colcon::

    cd src/major_project/tour_guide_tb4
    python3 -m tour_guide_tb4.layout

Nothing here imports ROS.
"""

import argparse
from dataclasses import dataclass
import math
import os
from typing import List, Tuple

import yaml

from tour_guide_tb4.grid_map import write_pgm

FREE, OCCUPIED, UNKNOWN = 254, 0, 205

WALL_COLOR = '0.85 0.82 0.75 1'
BOARD_COLOR = '0.72 0.55 0.35 1'   # cardboard
TABLE_COLOR = '0.40 0.30 0.22 1'


@dataclass(frozen=True)
class Rect:
    """A box seen from above: center, size, heading, and how tall it is."""

    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    yaw: float
    height: float
    color: str
    in_world: bool = True   # False = map only (e.g. the dock, which Gazebo spawns itself)

    def contains(self, x: float, y: float, pad: float = 0.0) -> bool:
        """Return True if (x, y) is inside the box grown by ``pad`` on each side."""
        dx, dy = x - self.cx, y - self.cy
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        lx, ly = c * dx - s * dy, s * dx + c * dy
        return abs(lx) <= self.sx / 2.0 + pad and abs(ly) <= self.sy / 2.0 + pad


@dataclass(frozen=True)
class Layout:
    """The parsed layout file."""

    name: str
    resolution: float
    margin: float
    width: float          # room interior along x (m)
    depth: float          # room interior along y (m)
    wall_thickness: float
    wall_height: float
    spawn: Tuple[float, float, float]
    rects: List[Rect]


def parse_layout(data: dict) -> Layout:
    """Turn loaded YAML into a :class:`Layout` with every box listed."""
    room = data['room']
    wall = data.get('wall', {})
    t = float(wall.get('thickness', 0.10))
    h = float(wall.get('height', 0.60))
    w, d = float(room['width']), float(room['depth'])
    rects = [
        Rect('wall_south', w / 2, -t / 2, w + 2 * t, t, 0.0, h, WALL_COLOR),
        Rect('wall_north', w / 2, d + t / 2, w + 2 * t, t, 0.0, h, WALL_COLOR),
        Rect('wall_west', -t / 2, d / 2, t, d, 0.0, h, WALL_COLOR),
        Rect('wall_east', w + t / 2, d / 2, t, d, 0.0, h, WALL_COLOR),
    ]
    for b in data.get('boards', []):
        rects.append(Rect(b['name'], float(b['x']), float(b['y']), float(b['length']),
                          float(b.get('thickness', 0.05)), float(b.get('yaw', 0.0)),
                          float(b.get('height', 1.0)), BOARD_COLOR))
    for tb in data.get('tables', []):
        rects.append(Rect(tb['name'], float(tb['x']), float(tb['y']), float(tb['size_x']),
                          float(tb['size_y']), float(tb.get('yaw', 0.0)),
                          float(tb.get('height', 0.75)), TABLE_COLOR))
    dock = data.get('dock_footprint')
    if dock:
        rects.append(Rect('dock', float(dock['x']), float(dock['y']), float(dock['size_x']),
                          float(dock['size_y']), float(dock.get('yaw', 0.0)), 0.1,
                          TABLE_COLOR, in_world=False))
    spawn = data['robot_spawn']
    return Layout(
        name=str(data.get('name', 'repf_b4')),
        resolution=float(data.get('resolution', 0.05)),
        margin=float(data.get('margin', 0.5)),
        width=w, depth=d, wall_thickness=t, wall_height=h,
        spawn=(float(spawn['x']), float(spawn['y']), float(spawn.get('yaw', 0.0))),
        rects=rects)


def load_layout(path: str) -> Layout:
    """Load and parse a layout YAML file."""
    with open(path) as f:
        return parse_layout(yaml.safe_load(f))


# ------------------------------------------------------------------ map
def build_map(layout: Layout) -> Tuple[int, int, Tuple[float, float], List[int]]:
    """Rasterize the layout.

    Returns:
        ``(width, height, origin_xy, pixels)`` with pixels top row first, the
        way PGM files store them.

    """
    res = layout.resolution
    pad = layout.margin + layout.wall_thickness
    origin = (-pad, -pad)
    width = int(math.ceil((layout.width + 2 * pad) / res))
    height = int(math.ceil((layout.depth + 2 * pad) / res))
    pixels = []
    for row in range(height):
        y = origin[1] + (height - row - 0.5) * res
        for col in range(width):
            x = origin[0] + (col + 0.5) * res
            if any(r.contains(x, y, pad=res / 2.0) for r in layout.rects):
                pixels.append(OCCUPIED)
            elif 0.0 <= x <= layout.width and 0.0 <= y <= layout.depth:
                pixels.append(FREE)
            else:
                pixels.append(UNKNOWN)
    return width, height, origin, pixels


def write_map(layout: Layout, maps_dir: str) -> str:
    """Write ``<name>.pgm`` and ``<name>.yaml`` into ``maps_dir``; return the yaml path."""
    os.makedirs(maps_dir, exist_ok=True)
    width, height, origin, pixels = build_map(layout)
    pgm = f'{layout.name}.pgm'
    write_pgm(os.path.join(maps_dir, pgm), width, height, pixels)
    yaml_path = os.path.join(maps_dir, f'{layout.name}.yaml')
    with open(yaml_path, 'w') as f:
        f.write(f'# Generated from config/b4_layout.yaml by tour_guide_tb4/layout.py.\n'
                f'image: {pgm}\n'
                f'mode: trinary\n'
                f'resolution: {layout.resolution}\n'
                f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n'
                f'negate: 0\n'
                f'occupied_thresh: 0.65\n'
                f'free_thresh: 0.196\n')
    return yaml_path


# ---------------------------------------------------------------- world
def _box_sdf(r: Rect) -> str:
    geo = f'<geometry><box><size>{r.sx:.4f} {r.sy:.4f} {r.height:.3f}</size></box></geometry>'
    return f"""    <model name='{r.name}'>
      <static>true</static>
      <pose>{r.cx:.4f} {r.cy:.4f} {r.height / 2:.4f} 0 0 {r.yaw:.4f}</pose>
      <link name='link'>
        <collision name='collision'>{geo}</collision>
        <visual name='visual'>{geo}
          <material><ambient>{r.color}</ambient><diffuse>{r.color}</diffuse></material>
        </visual>
      </link>
    </model>
"""


def build_sdf(layout: Layout) -> str:
    """Return the Gazebo world as SDF text."""
    boxes = ''.join(_box_sdf(r) for r in layout.rects if r.in_world)
    return f"""<?xml version='1.0'?>
<!--
  {layout.name}.sdf: our best guess of REPF B4 for the Tour Guide TurtleBot.
  Room interior spans x = 0 to {layout.width} m, y = 0 to {layout.depth} m.
  Generated from config/b4_layout.yaml by tour_guide_tb4/layout.py, together
  with maps/{layout.name}.pgm, so the Nav2 map always matches this world.
  Tables are solid boxes so the lidar sees the same shape the map has.
-->
<sdf version='1.8'>
  <world name='{layout.name}'>
    <physics name='3ms' type='ignored'>
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin name='gz::sim::systems::Physics' filename='gz-sim-physics-system'/>
    <plugin name='gz::sim::systems::UserCommands' filename='gz-sim-user-commands-system'/>
    <plugin name='gz::sim::systems::SceneBroadcaster'
            filename='gz-sim-scene-broadcaster-system'/>
    <plugin name='gz::sim::systems::Contact' filename='gz-sim-contact-system'/>

    <light name='sun' type='directional'>
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type='adiabatic'/>
    <scene>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>true</shadows>
    </scene>

    <model name='ground_plane'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'>
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

{boxes}  </world>
</sdf>
"""


def write_world(layout: Layout, worlds_dir: str) -> str:
    """Write ``<name>.sdf`` into ``worlds_dir`` and return its path."""
    os.makedirs(worlds_dir, exist_ok=True)
    path = os.path.join(worlds_dir, f'{layout.name}.sdf')
    with open(path, 'w') as f:
        f.write(build_sdf(layout))
    return path


def main(argv=None) -> None:
    """Command line entry point: regenerate the world and the map."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--layout', default=os.path.join(here, 'config', 'b4_layout.yaml'))
    parser.add_argument('--out', default=here,
                        help='package folder; writes <out>/worlds and <out>/maps')
    args = parser.parse_args(argv)
    layout = load_layout(args.layout)
    world = write_world(layout, os.path.join(args.out, 'worlds'))
    map_yaml = write_map(layout, os.path.join(args.out, 'maps'))
    boxes = sum(1 for r in layout.rects if r.in_world)
    print(f'wrote {world} ({boxes} boxes) and {map_yaml}')


if __name__ == '__main__':
    main()
