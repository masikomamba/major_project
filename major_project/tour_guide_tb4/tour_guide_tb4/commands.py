"""Operator commands for the tour, as typed on ``/tour/command``.

Examples::

    start                          all stops, no time limit
    start all 180                  all stops that fit in 180 seconds
    start 5m                       same as "start all 300"
    start welcome,lab_corner 180   only these stops, 180 seconds
    plan all 120                   show what "start all 120" would do, without moving
    pause | resume | skip | end | status

Higher priority commands (pause, skip, end) always beat the planned tour, the
same way a higher priority behavior always won in Project 1. Nothing here
imports ROS.
"""

from dataclasses import dataclass
import re
from typing import List, Optional

KINDS = ('start', 'plan', 'pause', 'resume', 'skip', 'end', 'status')
_ALIASES = {'stop': 'end', 'continue': 'resume', 'go': 'resume', 'next': 'skip'}
_DURATION = re.compile(r'^(\d+(?:\.\d+)?)(s|sec|secs|m|min|mins)?$')


@dataclass(frozen=True)
class Command:
    """A parsed operator command."""

    kind: str
    stops: Optional[List[str]] = None   # None means all stops
    time_limit: Optional[float] = None  # seconds; None means no limit

    def to_text(self) -> str:
        """Turn the command back into the text form (used by voice and the web page)."""
        if self.kind not in ('start', 'plan'):
            return self.kind
        parts = [self.kind, 'all' if self.stops is None else ','.join(self.stops)]
        if self.time_limit is not None:
            parts.append(f'{self.time_limit:g}')
        return ' '.join(parts)


def parse_duration(token: str) -> Optional[float]:
    """Return seconds for ``180``, ``180s``, ``3m`` or ``3min``; None if not a duration."""
    match = _DURATION.match(token.lower())
    if not match:
        return None
    value = float(match.group(1))
    unit = match.group(2) or 's'
    return value * 60.0 if unit.startswith('m') else value


def parse_command(text: str) -> Command:
    """Parse one command line. Raises ``ValueError`` with a helpful message."""
    words = text.strip().split()
    if not words:
        raise ValueError('empty command')
    kind = _ALIASES.get(words[0].lower(), words[0].lower())
    if kind not in KINDS:
        raise ValueError(f'unknown command "{words[0]}" (try: {", ".join(KINDS)})')
    args = words[1:]
    if kind not in ('start', 'plan'):
        if args:
            raise ValueError(f'"{kind}" takes no arguments')
        return Command(kind)

    stops: Optional[List[str]] = None
    time_limit: Optional[float] = None
    for arg in args:
        seconds = parse_duration(arg)
        if seconds is not None:
            if time_limit is not None:
                raise ValueError('more than one time limit given')
            if seconds <= 0:
                raise ValueError('time limit must be positive')
            time_limit = seconds
        elif arg.lower() == 'all':
            stops = None
        else:
            names = [n for n in arg.split(',') if n]
            stops = (stops or []) + names
    return Command(kind, stops, time_limit)
