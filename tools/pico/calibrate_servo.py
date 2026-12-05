#!/usr/bin/env python3
"""
Step the claw's servo from the keyboard, to find main.py's DUTY_CLOSED and DUTY_OPEN.

Stops the Pico's main.py (the claw doesn't move) and sets the servo's PWM duty
directly, starting from where it is. Run it on the computer the Pico is plugged into:

    python3 tools/pico/calibrate_servo.py /dev/cu.usbmodem11101     (Mac)
    python3 tools/pico/calibrate_servo.py /dev/ttyACM0              (Pi)

Keys:
    up / down       +25 / -25
    right / left    +5 / -5
    q               quit, leaving the servo where it is

main.py stays stopped afterwards; unplug and plug in the Pico (or upload main.py) to
start it again, which moves the servo to its start position. Duty is duty_u16 at 50 Hz:
3277 is a 1.0 ms pulse, 4915 is 1.5 ms. It's kept within 1640-8190 (0.5-2.5 ms) so the
servo isn't driven into its end stops.
"""

import sys
import termios
import time
import tty

import serial

MIN_DUTY, MAX_DUTY = 1640, 8190


class Pico:
    """Run one-line commands on the Pico through MicroPython's raw REPL."""

    def __init__(self, port):
        self._serial = serial.Serial(port, 115200, timeout=0.1)
        self._serial.write(b'\r\x03\x03')  # Stop main.py
        self._drain(0.8)
        self._serial.write(b'\x01')        # Raw REPL: no echo, plain results
        self._drain(0.4)

    def run(self, code):
        self._serial.write(code.encode() + b'\x04')
        reply = self._drain(0.3).decode(errors='replace')
        if not reply.startswith('OK'):
            raise RuntimeError(f'Pico said: {reply!r}')
        output, _, error = reply[2:].partition('\x04')
        error = error.split('\x04')[0]
        if error.strip():
            raise RuntimeError(error.strip())
        return output.strip()

    def close(self):
        self._serial.write(b'\x02')  # Back to the normal prompt; main.py stays stopped
        self._drain(0.2)
        self._serial.close()

    def _drain(self, seconds):
        end, data = time.monotonic() + seconds, b''
        while time.monotonic() < end:
            data += self._serial.read(4096)
        return data


def read_key():
    key = sys.stdin.read(1)
    if key == '\x1b':
        key += sys.stdin.read(2)
    return {'\x1b[A': 'up', '\x1b[B': 'down', '\x1b[C': 'right', '\x1b[D': 'left'}.get(key, key)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    pico = Pico(sys.argv[1])
    # main.py's servo object, or a new one on GP0 if main.py never ran
    pico.run("try:\n servo\nexcept NameError:\n from machine import Pin, PWM\n"
             " servo = PWM(Pin(0))\n servo.freq(50)")
    duty = int(pico.run('print(servo.duty_u16())'))
    print(__doc__.split('Keys:')[1].split('main.py stays')[0])
    steps = {'up': 25, 'down': -25, 'right': 5, 'left': -5}

    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin)
        while True:
            pulse_us = duty * 20000 / 65535
            print(f'\rduty {duty:5d}   pulse {pulse_us:6.0f} us   ', end='', flush=True)
            key = read_key()
            if key == 'q':
                break
            if key in steps:
                duty = max(MIN_DUTY, min(MAX_DUTY, duty + steps[key]))
                pico.run(f'servo.duty_u16({duty})')
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print(f'\nLeft the servo at duty {duty}. main.py is stopped until the Pico restarts.')
        pico.close()


if __name__ == '__main__':
    main()
