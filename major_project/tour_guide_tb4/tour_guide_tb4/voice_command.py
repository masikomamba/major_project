"""ROS 2 node: let a visitor just say how much time they have.

Listens on the laptop's microphone (or a USB mic plugged into it, so we do
not change the TurtleBot's hardware), runs Vosk offline speech recognition
with a small word list, turns "I have five minutes" into
``start all 300`` and publishes it on ``/tour/command``. The tour controller
already understands that, so nothing else had to change. The controller
answers out loud ("Got it, a 5 minute tour with 4 stops."); if we did not
understand, this node asks again. Typing a command still works as a backup.

The same node handles "pause", "skip this one", "resume" and "end the tour".

Setup (once)::

    pip3 install --user vosk sounddevice
    wget https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
    unzip vosk-model-small-en-us-0.15.zip -d ~/

Testing with recorded clips instead of the microphone::

    ros2 run tour_guide_tb4 voice_command --ros-args -p audio_file:=clip.wav
    ros2 run tour_guide_tb4 voice_eval clips/labels.csv      # accuracy over many clips
"""

import argparse
import csv
import json
import os
import queue
import threading
import time
from typing import Optional
import wave

from tour_guide_tb4.speech_parse import parse_utterance, VOCABULARY

DEFAULT_MODEL = os.path.join(os.path.expanduser('~'), 'vosk-model-small-en-us-0.15')
RETRY_PROMPT = "Sorry, I didn't catch that. How many minutes do you have?"


def make_recognizer(model_path: str, sample_rate: float, use_grammar: bool = True):
    """Load Vosk and return a recognizer limited to our vocabulary."""
    from vosk import KaldiRecognizer, Model, SetLogLevel  # imported here: optional
    SetLogLevel(-1)
    model = Model(os.path.expanduser(model_path))
    if use_grammar:
        return KaldiRecognizer(model, sample_rate, json.dumps(VOCABULARY + ['[unk]']))
    return KaldiRecognizer(model, sample_rate)


def transcribe_wav(recognizer, path: str) -> str:
    """Run a whole 16-bit mono WAV file through the recognizer and return the words."""
    with wave.open(path, 'rb') as wav:
        if wav.getnchannels() != 1 or wav.getsampwidth() != 2:
            raise ValueError(f'{path}: need 16-bit mono audio')
        words = []
        while True:
            data = wav.readframes(4000)
            if not data:
                break
            if recognizer.AcceptWaveform(data):
                words.append(json.loads(recognizer.Result()).get('text', ''))
        words.append(json.loads(recognizer.FinalResult()).get('text', ''))
    return ' '.join(w for w in words if w)


def eval_main(argv=None) -> None:
    """Score the recognizer on recorded clips (CSV of ``file,expected_command``)."""
    parser = argparse.ArgumentParser(description='Measure voice command accuracy.')
    parser.add_argument('labels', help='CSV with columns file,expected')
    parser.add_argument('--model', default=DEFAULT_MODEL)
    parser.add_argument('--no-grammar', action='store_true')
    args = parser.parse_args(argv)
    folder = os.path.dirname(os.path.abspath(args.labels))
    right = total = 0
    with open(args.labels, newline='') as f:
        for row in csv.DictReader(f):
            path = os.path.join(folder, row['file'])
            with wave.open(path, 'rb') as wav:
                rate = wav.getframerate()
            recognizer = make_recognizer(args.model, rate, not args.no_grammar)
            heard = transcribe_wav(recognizer, path)
            got = parse_utterance(heard)
            ok = got == row['expected'].strip()
            right += ok
            total += 1
            print(f'{"ok  " if ok else "MISS"} {row["file"]}: heard "{heard}" -> {got} '
                  f'(expected {row["expected"].strip()})')
    if total:
        print(f'{right}/{total} correct ({100.0 * right / total:.0f}%)')


def main(args=None):
    """Entry point for ``ros2 run tour_guide_tb4 voice_command``."""
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, String

    from tour_guide_tb4.speaker import Speaker

    class VoiceCommand(Node):
        """Microphone -> Vosk -> tour command."""

        def __init__(self):
            super().__init__('voice_command')
            defaults = {
                'model_path': DEFAULT_MODEL,
                'sample_rate': 16000,
                'device': -1,              # -1 = default microphone
                'audio_file': '',          # test with a WAV file instead of the mic
                'use_grammar': True,
                'command_topic': 'tour/command',
                'speech_enabled': True,
                'speech_command': 'espeak',
                'speech_wpm': 130,
                'ignore_after_speech': 0.7,  # s to keep ignoring the mic after we talk
            }
            for name, value in defaults.items():
                self.declare_parameter(name, value)
            p = self._param
            self._pub = self.create_publisher(String, p('command_topic'), 10)
            self._speaker = Speaker(p('speech_command'), p('speech_wpm'), p('speech_enabled'))
            self._robot_speaking = False
            self._quiet_since = 0.0
            self.create_subscription(Bool, 'tour/speaking', self._on_speaking, 10)
            self._audio: 'queue.Queue[bytes]' = queue.Queue()
            self._recognizer = make_recognizer(p('model_path'), float(p('sample_rate')),
                                               p('use_grammar'))
            self._stop = threading.Event()
            self._thread = threading.Thread(target=self._listen, daemon=True)
            self._thread.start()
            self.get_logger().info('Listening. Try "I have five minutes".')

        def _param(self, name):
            return self.get_parameter(name).value

        def _on_speaking(self, msg: Bool) -> None:
            if self._robot_speaking and not msg.data:
                self._quiet_since = time.monotonic()
            self._robot_speaking = msg.data

        def _deaf(self) -> bool:
            """Ignore the mic while the robot (or we) talk, so we don't hear ourselves."""
            if self._robot_speaking or self._speaker.is_speaking():
                return True
            return time.monotonic() - self._quiet_since < self._param('ignore_after_speech')

        def _handle_text(self, text: str) -> None:
            text = text.strip()
            if not text:
                return
            command = parse_utterance(text)
            if command is None:
                self.get_logger().info(f'Heard "{text}" but did not understand it')
                self._speaker.say(RETRY_PROMPT)
                self._quiet_since = time.monotonic()
                return
            self.get_logger().info(f'Heard "{text}" -> {command}')
            self._pub.publish(String(data=command))

        def _listen(self) -> None:
            audio_file = self._param('audio_file')
            if audio_file:
                self._handle_text(transcribe_wav(self._recognizer, audio_file))
                return
            try:
                import sounddevice
            except ImportError:
                self.get_logger().error('pip3 install --user sounddevice')
                return
            device: Optional[int] = self._param('device')
            if device is not None and device < 0:
                device = None
            with sounddevice.RawInputStream(
                    samplerate=self._param('sample_rate'), blocksize=8000, device=device,
                    dtype='int16', channels=1,
                    callback=lambda data, frames, t, status: self._audio.put(bytes(data))):
                while not self._stop.is_set():
                    try:
                        data = self._audio.get(timeout=0.5)
                    except queue.Empty:
                        continue
                    if self._deaf():
                        self._recognizer.Reset()
                        continue
                    if self._recognizer.AcceptWaveform(data):
                        result = json.loads(self._recognizer.Result())
                        self._handle_text(result.get('text', ''))

        def shutdown(self) -> None:
            self._stop.set()
            self._speaker.stop()

    rclpy.init(args=args)
    try:
        node = VoiceCommand()
    except (ImportError, OSError) as error:
        print(f'voice_command could not start: {error}\n'
              'Install Vosk (pip3 install --user vosk sounddevice) and download a model '
              f'to {DEFAULT_MODEL}.')
        rclpy.try_shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
