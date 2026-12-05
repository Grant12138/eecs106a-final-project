import math

from gripper.protocol import ClawLink
import pytest


class FakePico:
    """A stream that behaves like tools/pico/main.py: echo the line, then answer."""

    def __init__(self, banner=('Ready! Enter z:',)):
        self.lines_in = []
        self._pending = list(banner)
        self.stopped = False   # At the MicroPython prompt instead of running main.py
        self.silent = False
        self.angle = 0.0

    def reset_input_buffer(self):
        self._pending.clear()

    def write(self, data):
        text = data.decode().strip()
        self.lines_in.append(text)
        if self.silent:
            return
        self._pending.append(text)   # input() echoes what it reads
        if self.stopped:
            self._pending.append('>>> ')
            return
        try:
            z = float(text)
        except ValueError:
            self._pending.append(f'Invalid: {text}')
            return
        self.angle = math.degrees(math.asin(max(0.0, min(1.0, z / 70.0))))
        duty = int(3277 + self.angle / 90.0 * (4915 - 3277))
        self._pending.append(f'z = {z} -> angle = {round(self.angle, 2)} deg, duty = {duty}')

    def flush(self):
        pass

    def readline(self):
        if not self._pending:
            return b''
        return (self._pending.pop(0) + '\r\n').encode()


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        self.now += 0.1  # Each read takes the read timeout
        return self.now


def test_move_sends_z_and_reads_the_answer_past_the_echo():
    pico = FakePico()
    ok, message = ClawLink(pico, FakeClock()).move(40, 1.0)
    assert ok, message
    assert pico.lines_in == ['40']
    assert pico.angle == pytest.approx(34.85, abs=0.01)
    assert 'angle 34.85 deg' in message


def test_fractional_z():
    pico = FakePico()
    assert ClawLink(pico, FakeClock()).move(12.5, 1.0)[0]
    assert pico.lines_in == ['12.5']


def test_ping_moves_nothing():
    pico = FakePico()
    ok, message = ClawLink(pico, FakeClock()).ping(1.0)
    assert ok, message
    assert pico.lines_in == ['?']
    assert pico.angle == 0.0


def test_stopped_program_is_reported_not_restarted():
    pico = FakePico()
    pico.stopped = True
    ok, message = ClawLink(pico, FakeClock()).move(40, 1.0)
    assert not ok
    assert 'stopped' in message
    assert all('\x04' not in line and '\x03' not in line for line in pico.lines_in)


def test_no_answer_times_out():
    pico = FakePico()
    pico.silent = True
    clock = FakeClock()
    ok, message = ClawLink(pico, clock).move(40, 1.0)
    assert not ok
    assert 'No answer' in message
    assert clock.now == pytest.approx(1.0, abs=0.2)


def test_answer_for_another_z_is_a_failure():
    class Clamping(FakePico):
        def write(self, data):
            super().write(b'70\r\n' if data.decode().strip() == '90' else data)

    ok, message = ClawLink(Clamping(), FakeClock()).move(90, 1.0)
    assert not ok
    assert 'not 90' in message


def test_infinite_z_is_refused_before_sending():
    pico = FakePico()
    with pytest.raises(ValueError):
        ClawLink(pico, FakeClock()).move(math.inf, 1.0)
    assert pico.lines_in == []
