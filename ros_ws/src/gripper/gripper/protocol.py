"""
Talking to the claw's Raspberry Pi Pico (tools/pico/main.py), without ROS.

The Pico's program reads one number z per line (CR, LF or CR LF), turns the servo to
asin(z / 70), clamped to 0-90 degrees, and answers right away, before the servo has
moved. It echoes each line back first:

    sent:      40
    received:  40
               z = 40.0 -> angle = 34.85 deg, duty = 3911

Anything that isn't a number gets 'Invalid: <text>' and moves nothing, which makes
'?' a harmless way to check that the program is running. If it has stopped (a stray
Ctrl-C byte ends it), the Pico sits at the MicroPython prompt '>>>' instead.
"""

import math
import re
import time
from typing import Callable, Tuple

_MOVED = re.compile(r'^z = (\S+) -> angle = (\S+) deg, duty = (\d+)$')


class ClawLink:
    """
    Send z values and check the answers.

    The stream is anything with write(bytes), flush(), reset_input_buffer() and
    readline() -> bytes that returns b'' after a short read timeout, like pyserial's
    Serial.
    """

    def __init__(self, stream, clock: Callable[[], float] = time.monotonic):
        self._stream = stream
        self._clock = clock

    def move(self, z: float, timeout: float) -> Tuple[bool, str]:
        """Turn the servo for z; return (success, message) once the Pico has answered."""
        if not math.isfinite(z):
            raise ValueError(f'z must be a finite number, not {z}')
        text = f'{z:g}'

        def check(line):
            match = _MOVED.match(line)
            if not match:
                return None
            reported = float(match.group(1))
            if not math.isclose(reported, float(text), abs_tol=1e-9):
                return False, f'Pico moved for z = {reported}, not {text}'
            return True, f'z = {text}, angle {match.group(2)} deg'

        return self._send(text, check, timeout)

    def ping(self, timeout: float) -> Tuple[bool, str]:
        """Check the Pico's program is running, without moving anything."""
        return self._send(
            '?', lambda line: (True, 'answering') if line == 'Invalid: ?' else None, timeout)

    def _send(self, text: str, check, timeout: float) -> Tuple[bool, str]:
        self._stream.reset_input_buffer()  # Drop old answers and the startup banner
        self._stream.write(f'{text}\r\n'.encode())
        self._stream.flush()
        deadline = self._clock() + timeout
        while self._clock() < deadline:
            line = self._stream.readline().decode(errors='replace').strip()
            if not line or line == text:  # Nothing yet, or the echo of what was sent
                continue
            result = check(line)
            if result is not None:
                return result
            if line.startswith('Invalid:'):
                return False, f'Pico rejected {text!r}: {line}'
            if line.startswith('>>>') or line.startswith('Traceback'):
                return False, ("The Pico's program has stopped (it's at the MicroPython "
                               'prompt). Restarting it moves the servo to its start angle')
        return False, f'No answer to {text!r} in {timeout:g} s'
