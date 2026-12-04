"""Try out a tour plan and draw the route, without starting the robot.

Examples::

    ros2 run tour_guide_tb4 plan_tour                       # all stops, no limit
    ros2 run tour_guide_tb4 plan_tour --limit 180 --png route.png
    ros2 run tour_guide_tb4 plan_tour --stops welcome,lab_corner --limit 120

From the source folder without ROS: ``python3 -m tour_guide_tb4.plan_tour``.
The PNG shows the map (grown obstacles in light gray), the route in blue,
planned stops in green, dropped stops in red, and home in orange.
"""

import argparse
import os
import struct
from typing import List, Optional, Tuple
import zlib

from tour_guide_tb4.grid_map import GridMap
from tour_guide_tb4.planner import TourPlan, TourPlanner
from tour_guide_tb4.stops import load_stops

Color = Tuple[int, int, int]


def default_paths() -> Tuple[str, str]:
    """Return (map yaml, stops yaml), from the installed package or the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('tour_guide_tb4')
    except Exception:  # not installed / no ROS: use the source folder
        share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return (os.path.join(share, 'maps', 'repf_b4.yaml'),
            os.path.join(share, 'config', 'stops.yaml'))


def write_png(path: str, width: int, height: int, rows: List[List[Color]]) -> None:
    """Write an RGB PNG using only the standard library."""
    raw = b''.join(b'\x00' + bytes(c for px in row for c in px) for row in rows)

    def chunk(kind: bytes, data: bytes) -> bytes:
        body = kind + data
        return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))

    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n')
        f.write(chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)))
        f.write(chunk(b'IDAT', zlib.compress(raw, 9)))
        f.write(chunk(b'IEND', b''))


def draw_plan(planner: TourPlanner, raw: GridMap, plan: TourPlan, path: str,
              scale: int = 4) -> None:
    """Draw the map, the route and the stops into a PNG file."""
    grid = planner.grid
    factor = max(1, round(grid.resolution / raw.resolution))
    width, height = raw.width * scale, raw.height * scale
    rows = []
    for py in range(height):
        iy = raw.height - 1 - py // scale
        row = []
        for px in range(width):
            ix = px // scale
            if raw.blocked[iy][ix]:
                row.append((40, 40, 40))
            elif grid.blocked[min(iy // factor, grid.height - 1)][min(ix // factor,
                                                                      grid.width - 1)]:
                row.append((205, 205, 205))
            else:
                row.append((255, 255, 255))
        rows.append(row)

    def dot(x: float, y: float, color: Color, radius: int) -> None:
        cx = int((x - raw.origin[0]) / raw.resolution * scale)
        cy = height - 1 - int((y - raw.origin[1]) / raw.resolution * scale)
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy <= radius * radius and 0 <= cx + dx < width and \
                        0 <= cy + dy < height:
                    rows[cy + dy][cx + dx] = color

    for cell in planner.route_cells(plan):
        x, y = grid.cell_to_world(cell)
        dot(x, y, (30, 90, 220), scale)
    for name, stop in planner.stops.items():
        color = (40, 170, 70) if name in plan.names else (210, 50, 50)
        dot(stop.pose.x, stop.pose.y, color, 3 * scale)
    home = planner.stops_file.home
    dot(home.x, home.y, (240, 140, 20), 3 * scale)
    write_png(path, width, height, rows)


def main(argv: Optional[List[str]] = None) -> None:
    """Command line entry point."""
    map_default, stops_default = default_paths()
    parser = argparse.ArgumentParser(description='Plan a tour without the robot.')
    parser.add_argument('--map', default=map_default, help='Nav2 map yaml')
    parser.add_argument('--stops-file', default=stops_default)
    parser.add_argument('--stops', default='all', help='comma list of stop names, or all')
    parser.add_argument('--limit', type=float, default=None, help='time limit in seconds')
    parser.add_argument('--speed', type=float, default=0.2, help='average speed (m/s)')
    parser.add_argument('--turn-overhead', type=float, default=5.0)
    parser.add_argument('--robot-radius', type=float, default=0.22)
    parser.add_argument('--png', default=None, help='write a picture of the route here')
    args = parser.parse_args(argv)

    raw = GridMap.from_yaml(args.map)
    planner = TourPlanner(raw, load_stops(args.stops_file), robot_radius=args.robot_radius,
                          speed=args.speed, turn_overhead=args.turn_overhead)
    names = None if args.stops == 'all' else [n for n in args.stops.split(',') if n]
    plan = planner.plan(names, args.limit)
    print(plan.summary())
    print(f'{"stop":<18} {"script":<6} {"leg m":>6} {"leg s":>6} {"talk s":>6} {"arrive":>7}')
    for p in plan.stops:
        print(f'{p.name:<18} {"short" if p.short else "long":<6} {p.leg_distance:6.2f} '
              f'{p.leg_time:6.1f} {p.talk_time:6.1f} {p.arrival:7.1f}')
    print(f'{"(home)":<18} {"":<6} {plan.return_distance:6.2f} {plan.return_time:6.1f}')
    print(f'driving {plan.travel_time:.1f} s + talking {plan.talk_time:.1f} s = '
          f'{plan.total_time:.1f} s ({plan.total_time / 60.0:.1f} min)')
    if plan.over_budget:
        print('warning: the required stops alone are over the time limit')
    if args.png:
        draw_plan(planner, raw, plan, args.png)
        print(f'wrote {args.png}')


if __name__ == '__main__':
    main()
