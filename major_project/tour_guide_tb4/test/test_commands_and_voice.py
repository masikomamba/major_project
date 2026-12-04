"""Typed operator commands and the spoken-words-to-command parser."""

import pytest

from tour_guide_tb4.commands import Command, parse_command
from tour_guide_tb4.speech_parse import (
    describe_seconds, parse_duration, parse_utterance, tokenize, VOCABULARY)


@pytest.mark.parametrize('text, expected', [
    ('start', Command('start')),
    ('start all 180', Command('start', None, 180.0)),
    ('start 5m', Command('start', None, 300.0)),
    ('start welcome,lab_corner 180', Command('start', ['welcome', 'lab_corner'], 180.0)),
    ('plan all 2min', Command('plan', None, 120.0)),
    ('PAUSE', Command('pause')),
    ('stop', Command('end')),
    ('continue', Command('resume')),
])
def test_parse_command(text, expected):
    assert parse_command(text) == expected


@pytest.mark.parametrize('text', ['', 'dance', 'pause now', 'start all 0', 'start 60 90'])
def test_bad_commands(text):
    with pytest.raises(ValueError):
        parse_command(text)


def test_command_round_trip():
    for text in ('start all 300', 'start welcome,workbench 120', 'skip', 'start all'):
        assert parse_command(parse_command(text).to_text()) == parse_command(text)


@pytest.mark.parametrize('said, seconds', [
    ('i have five minutes', 300),
    ('twenty five minutes', 1500),
    ('ninety seconds', 90),
    ('a minute and a half', 90),
    ('two and a half minutes', 150),
    ('half a minute', 30),
    ('one minute thirty', 90),
    ('a couple of minutes', 120),
    ('5 minutes', 300),
    ('ten', 600),
    ('half an hour', 1800),
])
def test_spoken_durations(said, seconds):
    assert parse_duration(tokenize(said)) == pytest.approx(seconds)


@pytest.mark.parametrize('said, command', [
    ('i have five minutes', 'start all 300'),
    ('i only have three minutes please', 'start all 180'),
    ('start the tour', 'start'),
    ('pause', 'pause'),
    ('wait', 'pause'),
    ('go on', 'resume'),
    ('skip this one', 'skip'),
    ('end the tour', 'end'),
    ('stop', 'end'),
    ('[unk] [unk]', None),
    ('the', None),
])
def test_spoken_commands(said, command):
    assert parse_utterance(said) == command


def test_every_word_we_parse_is_in_the_vosk_vocabulary():
    for phrase in ('i have twenty five minutes', 'a minute and a half', 'skip this one',
                   'end the tour', 'go on', 'half an hour'):
        for word in tokenize(phrase):
            assert word in VOCABULARY


def test_confirmation_wording():
    assert describe_seconds(300) == '5 minute'
    assert describe_seconds(90) == '1.5 minute'
    assert describe_seconds(45) == '45 second'
