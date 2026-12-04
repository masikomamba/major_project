"""Tour stops: where each exhibit is and what the robot says there.

The stops live in ``config/stops.yaml``. Each one has a pose on the map, a
priority (how much we want to show it), whether it is required, a long and a
short script, and the AprilTag id on its stand. Nothing here imports ROS.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional

import yaml

#: How fast espeak talks at "-s 130" (130 words a minute), used to guess script length.
WORDS_PER_SECOND = 2.2


def speech_seconds(text: str) -> float:
    """Return a rough guess of how long it takes to say ``text`` out loud."""
    words = len(text.split())
    return 0.0 if words == 0 else 1.0 + words / WORDS_PER_SECOND


@dataclass(frozen=True)
class Pose2D:
    """A position and heading on the map (meters, radians)."""

    x: float
    y: float
    yaw: float = 0.0

    def distance_to(self, other: 'Pose2D') -> float:
        """Return the straight-line distance to another pose."""
        return math.hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class Stop:
    """One exhibit on the tour."""

    name: str
    pose: Pose2D
    title: str = ''
    priority: float = 1.0
    required: bool = False
    first: bool = False
    text: str = ''
    short_text: str = ''
    talk_time: float = 0.0
    short_talk_time: float = 0.0
    tag_id: Optional[int] = None
    extra: Dict[str, object] = field(default_factory=dict, compare=False, hash=False)

    def script(self, short: bool) -> str:
        """Return the short or long script; with no short one, the long one."""
        if short and self.short_text:
            return self.short_text
        return self.text

    def talk_seconds(self, short: bool) -> float:
        """Return how long the presentation takes with the chosen script."""
        if short and self.short_text:
            return self.short_talk_time
        return self.talk_time


def _stop_from_dict(name: str, data: dict) -> Stop:
    text = str(data.get('text', '')).strip()
    short_text = str(data.get('short_text', '')).strip()
    talk_time = float(data.get('talk_time', speech_seconds(text)))
    short_talk_time = float(data.get('short_talk_time', speech_seconds(short_text)))
    tag = data.get('tag_id')
    known = {'x', 'y', 'yaw', 'title', 'priority', 'required', 'first', 'text',
             'short_text', 'talk_time', 'short_talk_time', 'tag_id'}
    return Stop(
        name=name,
        pose=Pose2D(float(data['x']), float(data['y']), float(data.get('yaw', 0.0))),
        title=str(data.get('title', name.replace('_', ' ').title())),
        priority=float(data.get('priority', 1.0)),
        required=bool(data.get('required', False)),
        first=bool(data.get('first', False)),
        text=text,
        short_text=short_text,
        talk_time=talk_time,
        short_talk_time=min(short_talk_time, talk_time) if short_text else talk_time,
        tag_id=None if tag is None else int(tag),
        extra={k: v for k, v in data.items() if k not in known})


@dataclass(frozen=True)
class StopsFile:
    """Everything in ``stops.yaml``: the home pose and the list of stops."""

    home: Pose2D
    dock: Pose2D
    stops: List[Stop]

    def by_name(self) -> Dict[str, Stop]:
        """Return the stops in a dict keyed by name."""
        return {s.name: s for s in self.stops}


def parse_stops(data: dict) -> StopsFile:
    """Build a :class:`StopsFile` from already-loaded YAML data."""
    home = data['home']
    dock = data.get('dock', home)
    stops = [_stop_from_dict(name, d) for name, d in data['stops'].items()]
    if len({s.name for s in stops}) != len(stops):
        raise ValueError('stop names must be unique')
    if sum(1 for s in stops if s.first) > 1:
        raise ValueError('only one stop can be marked first')
    return StopsFile(
        home=Pose2D(float(home['x']), float(home['y']), float(home.get('yaw', 0.0))),
        dock=Pose2D(float(dock['x']), float(dock['y']), float(dock.get('yaw', 0.0))),
        stops=stops)


def load_stops(path: str) -> StopsFile:
    """Load ``stops.yaml`` from disk."""
    with open(path) as f:
        return parse_stops(yaml.safe_load(f))
