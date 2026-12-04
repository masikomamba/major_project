"""Talk out loud through the laptop speaker with espeak.

The TurtleBot 4 has no real speaker (the Create 3 only beeps), so the laptop
running the tour does the talking. If espeak is not installed we still keep
time: :meth:`Speaker.is_speaking` stays True for as long as the text would
take to say, so the tour runs the same in a quiet simulator. No ROS here.
"""

import shutil
import subprocess
import time
from typing import Optional

from tour_guide_tb4.stops import speech_seconds


class Speaker:
    """Non-blocking text to speech."""

    def __init__(self, command: str = 'espeak', words_per_minute: int = 130,
                 enabled: bool = True):
        """Find the espeak program (or espeak-ng); fall back to timing only."""
        self._wpm = int(words_per_minute)
        self._binary: Optional[str] = None
        if enabled:
            self._binary = shutil.which(command) or shutil.which('espeak-ng')
        self._process: Optional[subprocess.Popen] = None
        self._quiet_until = 0.0

    @property
    def available(self) -> bool:
        """Return True if real audio will play."""
        return self._binary is not None

    def say(self, text: str) -> None:
        """Start saying ``text``, cutting off anything already playing."""
        self.stop()
        text = text.strip()
        if not text:
            return
        # Keep a timing estimate either way, in case espeak exits early.
        self._quiet_until = time.monotonic() + speech_seconds(text)
        if self._binary:
            try:
                self._process = subprocess.Popen(
                    [self._binary, '-s', str(self._wpm), text],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                self._process = None

    def is_speaking(self) -> bool:
        """Return True while audio is playing (or would be, without espeak)."""
        if self._process is not None:
            if self._process.poll() is None:
                return True
            self._process = None
            return False
        return time.monotonic() < self._quiet_until

    def stop(self) -> None:
        """Stop talking right away."""
        if self._process is not None and self._process.poll() is None:
            self._process.terminate()
        self._process = None
        self._quiet_until = 0.0
