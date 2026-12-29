"""The reader and the fake joystick, with a pretend clock: no hardware and no waiting."""

import threading
import time
from dataclasses import replace

import pytest
import serial
from fake_joystick import FakeJoystick

from f22sim.contracts import KeyState, StickStatus
from f22sim.input import create_input
from f22sim.input import ports as ports_module
from f22sim.input.pilot import PilotInput
from f22sim.input.protocol import format_sample
from f22sim.input.reader import StickReader


class Bench:
    """Runs the reader in the test's own thread. `events` are actions at given times."""

    def __init__(self, settings, **fake_options):
        self.now_s = 0.0
        self.retries = []
        self.fake = FakeJoystick(clock=lambda: self.now_s, sleep=self.advance, **fake_options)
        self.reader = StickReader(self.fake.open, clock=lambda: self.now_s, wait=self.wait)
        self.pilot = PilotInput(settings, self.reader)
        self.events = []
        self.history = []  # (time, command) after every advance

    def advance(self, seconds):
        self.now_s += seconds
        while self.events and self.events[0][0] <= self.now_s:
            self.events.pop(0)[1]()
        self.history.append((self.now_s, self.pilot.update(KeyState(), self.now_s, seconds)))

    def wait(self, seconds):
        self.retries.append(seconds)
        self.advance(seconds)
        return self.reader._stopping.is_set()

    def run(self, *events, until):
        self.events = [*events, (until, self.reader.close)]
        self.reader.run()

    def command_at(self, time_s):
        return next(command for when, command in self.history if when >= time_s)

    def status_at(self, time_s):
        return self.command_at(time_s).stick_status

    def set(self, **changes):
        return lambda: [setattr(self.fake, name, value) for name, value in changes.items()]


def test_connects_calibrates_and_flies(settings):
    bench = Bench(settings, damage_every=50)
    bench.run(until=3.0)
    assert bench.status_at(0.5) is StickStatus.CALIBRATING
    assert bench.status_at(1.1) is StickStatus.OK
    assert bench.command_at(2.5).roll > 0
    assert bench.reader.state.accepted == pytest.approx(196, abs=3)  # 100 per second
    assert bench.reader.state.rejected == 4


def test_unplugging_and_reconnecting_recovers(settings):
    bench = Bench(settings)
    bench.run(
        (2.0, bench.set(plugged_in=False)),
        (4.0, bench.set(plugged_in=True)),
        until=8.0,
    )
    assert bench.status_at(1.9) is StickStatus.OK
    assert bench.status_at(2.1) is StickStatus.NOT_CONNECTED
    assert bench.status_at(7.9) is StickStatus.OK
    assert bench.reader.state.session == 2


def test_silence_is_stale_and_recovers(settings):
    bench = Bench(settings)
    bench.run((2.0, bench.set(silent=True)), (3.0, bench.set(silent=False)), until=4.0)
    assert bench.status_at(2.2) is StickStatus.OK
    assert bench.status_at(2.3) is StickStatus.STALE
    assert bench.status_at(3.1) is StickStatus.OK


def test_faults_are_reported_and_clear(settings):
    bench = Bench(settings)
    bench.run(
        (2.0, bench.set(imu_failed=True)),
        (3.0, bench.set(imu_failed=False)),
        (4.0, bench.set(error="MPU9250 stopped answering")),
        until=5.0,
    )
    assert bench.status_at(2.5) is StickStatus.FAULT
    assert bench.status_at(3.5) is StickStatus.OK
    assert bench.status_at(4.9) is StickStatus.FAULT
    assert bench.reader.state.message == "MPU9250 stopped answering"


def test_retries_become_less_frequent_up_to_a_limit(settings):
    bench = Bench(settings)
    bench.fake.plugged_in = False
    bench.run(until=10.0)
    assert bench.retries[:5] == [0.25, 0.5, 1.0, 2.0, 2.0]
    assert "unplugged" in bench.reader.state.message


def test_a_good_connection_makes_retries_quick_again(settings):
    bench = Bench(settings)
    bench.fake.plugged_in = False
    bench.run(
        (5.0, bench.set(plugged_in=True)),
        (9.0, bench.set(plugged_in=False)),
        until=10.0,
    )
    assert bench.retries[:7] == [0.25, 0.5, 1.0, 2.0, 2.0, 0.25, 0.5]


def test_the_real_thread_reads_and_stops_promptly():
    received, closed = threading.Event(), threading.Event()

    class Connection:
        name = "COM3"

        def read(self):
            received.set()
            threading.Event().wait(0.01)
            return b""

        def close(self):
            closed.set()

    reader = StickReader(Connection)
    reader.start()
    assert received.wait(5)
    reader.close()
    assert not reader._thread.is_alive()
    assert closed.is_set()


def test_the_real_thread_stops_while_waiting_to_retry():
    tried = threading.Event()

    def missing():
        tried.set()
        raise OSError("busy")

    reader = StickReader(missing)
    reader.start()
    assert tried.wait(5)
    reader.close()
    assert not reader._thread.is_alive()


def test_create_input_works_when_no_joystick_is_plugged_in(settings, monkeypatch):
    monkeypatch.setattr(ports_module.list_ports, "comports", lambda: [])
    automatic = replace(settings, joystick=replace(settings.joystick, enabled=True, port="auto"))
    pilot = create_input(automatic)
    command = pilot.update(KeyState(), 0.0, 0.01)
    pilot.close()
    assert command.stick_status is StickStatus.NOT_CONNECTED


def test_create_input_reads_the_configured_port(settings, monkeypatch):
    opened = []
    second_read = threading.Event()  # by then, the first line has been handled

    class FakeSerial:
        in_waiting = 0

        def __init__(self, port, baud, timeout):
            opened.append((port, baud))
            self.reads = 0

        def read(self, count):
            if count == 0:
                return b""
            self.reads += 1
            if self.reads > 1:
                second_read.set()
                time.sleep(0.001)
            return format_sample(self.reads % 65536, 0, 0.0, 0.0, 0.0).encode() + b"\n"

        def close(self):
            pass

    monkeypatch.setattr(serial, "Serial", FakeSerial)
    # Not the shipped values, so a fixed port or baud rate in the code is noticed.
    joystick = replace(settings.joystick, enabled=True, port="COM77", baud=57600, stale_after_s=5.0)
    pilot = create_input(replace(settings, joystick=joystick))
    try:
        assert second_read.wait(5)
        command = pilot.update(KeyState(), time.perf_counter(), 0.01)
    finally:
        pilot.close()
    assert opened == [("COM77", 57600)]
    assert command.stick_status is StickStatus.OK
