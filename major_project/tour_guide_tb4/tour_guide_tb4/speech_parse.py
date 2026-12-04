"""Turn what a visitor says into a tour command.

The voice node gets plain words back from Vosk ("i have five minutes") and
this module turns them into the same text an operator would type
("start all 300"). It only needs a small vocabulary, which is also what we
give Vosk as its grammar so recognition is much more accurate.

Nothing here imports ROS or Vosk, so it is easy to test.
"""

import re
from typing import List, Optional

_ONES = {
    'zero': 0, 'oh': 0, 'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6,
    'seven': 7, 'eight': 8, 'nine': 9, 'ten': 10, 'eleven': 11, 'twelve': 12,
    'thirteen': 13, 'fourteen': 14, 'fifteen': 15, 'sixteen': 16, 'seventeen': 17,
    'eighteen': 18, 'nineteen': 19,
}
_TENS = {'twenty': 20, 'thirty': 30, 'forty': 40, 'fifty': 50, 'sixty': 60,
         'seventy': 70, 'eighty': 80, 'ninety': 90}
_UNITS = {'second': 1, 'seconds': 1, 'minute': 60, 'minutes': 60, 'hour': 3600,
          'hours': 3600}

#: Words Vosk is allowed to hear. Anything else comes back as "[unk]".
VOCABULARY: List[str] = sorted(
    set(_ONES) | set(_TENS) | set(_UNITS) |
    {'a', 'an', 'and', 'half', 'couple', 'of', 'i', 'have', 'got', 'only', 'about',
     'start', 'begin', 'tour', 'the', 'pause', 'wait', 'resume', 'continue', 'go', 'on',
     'skip', 'this', 'next', 'stop', 'end', 'done', 'please', 'give', 'me'})

#: Bare numbers up to this many are taken as minutes ("five" -> 5 minutes).
BARE_NUMBER_MAX_MINUTES = 60


def tokenize(text: str) -> List[str]:
    """Lowercase and split into words, dropping punctuation."""
    return re.findall(r"[a-z0-9']+|\d+(?:\.\d+)?", text.lower())


def parse_duration(words: List[str]) -> Optional[float]:
    """Return the number of seconds said in ``words``, or None.

    Handles "five minutes", "twenty five minutes", "ninety seconds",
    "a minute and a half", "two and a half minutes", "half an hour",
    "one minute thirty", "5 minutes" and a bare "five" (minutes).
    """
    total = 0.0
    number: Optional[float] = None
    from_article = False   # number came from "a"/"an", not a real number word
    last_unit: Optional[int] = None
    saw_unit = False
    for word in words:
        if word in _ONES or word in _TENS:
            value = _ONES.get(word, _TENS.get(word))
            if (number is not None and not from_article and number >= 20 and
                    number % 10 == 0 and value < 10):
                number += value   # "twenty" + "five"
            else:
                number = float(value)
            from_article = False
        elif re.fullmatch(r'\d+(?:\.\d+)?', word):
            number, from_article = float(word), False
        elif word in ('a', 'an'):
            if number is None:
                number, from_article = 1.0, True
        elif word == 'couple':
            number, from_article = 2.0, False
        elif word == 'half':
            if number is not None and from_article and last_unit is not None:
                total += 0.5 * last_unit       # "a minute and a half"
                number, from_article = None, False
            elif number is not None and not from_article:
                number += 0.5                  # "two and a half minutes"
            else:
                number, from_article = 0.5, False   # "half a minute"
        elif word in _UNITS:
            unit = _UNITS[word]
            total += (1.0 if number is None else number) * unit
            number, from_article = None, False
            last_unit, saw_unit = unit, True
    if number is not None and not from_article:
        if saw_unit:
            total += number   # "one minute thirty" -> the trailing number is seconds
        elif number <= BARE_NUMBER_MAX_MINUTES:
            total += number * 60.0
        else:
            total += number
    return total if total > 0 else None


def parse_utterance(text: str) -> Optional[str]:
    """Return the tour command text for what was said, or None if we did not get it."""
    words = tokenize(text.replace('[unk]', ' '))
    if not words:
        return None
    joined = ' '.join(words)
    if 'pause' in words or 'wait' in words:
        return 'pause'
    if 'resume' in words or 'continue' in words or 'go on' in joined:
        return 'resume'
    if 'skip' in words or 'next' in words:
        return 'skip'
    if 'stop' in words or 'end' in words or 'done' in words:
        return 'end'
    seconds = parse_duration(words)
    if seconds is not None:
        return f'start all {int(round(seconds))}'
    if 'start' in words or 'begin' in words:
        return 'start'
    return None


def describe_seconds(seconds: float) -> str:
    """Return "5 minute", "90 second" style text for spoken confirmations."""
    if seconds >= 60 and seconds % 30 == 0:
        minutes = seconds / 60.0
        return f'{minutes:g} minute'
    return f'{int(round(seconds))} second'
