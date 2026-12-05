#!/usr/bin/env python3
"""
Type claw gaps (z, in mm) and send them to the Pico, through the gripper node's client.

    python3 tools/pico/send_z.py /dev/cu.usbmodem11101     (Mac)
    python3 tools/pico/send_z.py /dev/ttyACM0              (Pi)

Enter a number to move the claw, an empty line to check the Pico is answering, q to quit.
"""

import os
import sys

import serial

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'ros_ws', 'src', 'gripper'))
from gripper.protocol import ClawLink  # noqa: E402


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    link = ClawLink(serial.Serial(sys.argv[1], 115200, timeout=0.1))
    print(__doc__.split('\n\n')[-1].strip())
    while True:
        text = input('z (mm)> ').strip()
        if text == 'q':
            break
        if not text:
            print('   ', link.ping(1.0)[1])
            continue
        try:
            z = float(text)
        except ValueError:
            print('    not a number')
            continue
        ok, message = link.move(z, 1.0)
        print('   ', message if ok else f'FAILED: {message}')


if __name__ == '__main__':
    main()
