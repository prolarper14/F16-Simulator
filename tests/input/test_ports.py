from types import SimpleNamespace

import pytest
import serial

from f22sim.input import ports
from f22sim.input.ports import choose_port, open_joystick

BLUETOOTH = SimpleNamespace(device="COM3", vid=None)
OTHER_USB = SimpleNamespace(device="COM1", vid=0x1234)
CLONE = SimpleNamespace(device="COM10", vid=0x1A86)
CLONE_2 = SimpleNamespace(device="COM4", vid=0x1A86)
ARDUINO = SimpleNamespace(device="COM12", vid=0x2341)


def test_prefers_a_real_arduino_then_an_adapter():
    assert choose_port([BLUETOOTH, CLONE, ARDUINO, OTHER_USB]) == "COM12"
    assert choose_port([BLUETOOTH, CLONE, CLONE_2, OTHER_USB]) == "COM4"


def test_never_takes_an_unrelated_port():
    with pytest.raises(OSError, match="No Arduino found"):
        choose_port([BLUETOOTH, OTHER_USB])


class FakeSerial:
    def __init__(self, port, baud, timeout):
        self.opened = (port, baud)
        self.timeout = timeout
        self.waiting = b"hello"

    @property
    def in_waiting(self):
        return len(self.waiting)

    def read(self, count):
        data, self.waiting = self.waiting[:count], self.waiting[count:]
        return data


def test_a_named_port_is_used_as_given(monkeypatch):
    monkeypatch.setattr(serial, "Serial", FakeSerial)
    monkeypatch.setattr(ports.list_ports, "comports", lambda: [ARDUINO])
    assert open_joystick("COM7", 115200)._serial.opened == ("COM7", 115200)
    automatic = open_joystick("auto", 115200)
    assert automatic._serial.opened == ("COM12", 115200)
    assert automatic.name == "COM12"


def test_reading_never_waits_for_long(monkeypatch):
    # Without a timeout, a silent joystick would keep the thread from stopping.
    monkeypatch.setattr(serial, "Serial", FakeSerial)
    timeout_s = open_joystick("COM7", 115200)._serial.timeout
    assert timeout_s is not None
    assert 0 < timeout_s <= 0.1


def test_reading_returns_everything_that_is_waiting(monkeypatch):
    monkeypatch.setattr(serial, "Serial", FakeSerial)
    connection = open_joystick("COM7", 115200)
    assert connection.read() == b"hello"
    assert connection.read() == b""
