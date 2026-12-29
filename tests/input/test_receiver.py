from f22sim.input.protocol import format_sample
from f22sim.input.receiver import LineReceiver


def line(sequence, roll_deg=0.0):
    return format_sample(sequence, 0, roll_deg, 0.0, 0.0).encode() + b"\r\n"


def connected():
    receiver = LineReceiver()
    receiver.connected("COM3")
    return receiver


def test_joins_a_line_that_arrives_in_pieces():
    receiver = connected()
    for byte in line(5):
        receiver.feed(bytes([byte]), 1.0)
    assert receiver.state.sample.sequence == 5
    assert receiver.state.rejected == 0


def test_keeps_only_the_newest_of_several_lines():
    receiver = connected()
    receiver.feed(line(1) + line(2) + line(3), 1.0)
    assert receiver.state.sample.sequence == 3
    assert receiver.state.accepted == 3


def test_damaged_lines_are_counted_and_change_nothing_else():
    receiver = connected()
    receiver.feed(line(1), 1.0)
    receiver.feed(b"JOY,1,2,\r\n\xff\xfe\r\nrubbish\r\n\r\n", 2.0)
    assert receiver.state.sample.received_s == 1.0
    assert receiver.state.rejected == 3  # the empty line does not count


def test_endless_rubbish_does_not_fill_the_memory():
    receiver = connected()
    for _ in range(1000):
        receiver.feed(b"x" * 100, 0.0)
    assert len(receiver._unfinished) <= 200
    receiver.feed(b"\n" + line(1), 0.0)
    assert receiver.state.sample.sequence == 1


def test_an_error_lasts_until_samples_return():
    receiver = connected()
    receiver.feed(b"ERROR,MPU9250 not found\r\n", 0.0)
    assert receiver.state.failed
    assert receiver.state.message == "MPU9250 not found"
    receiver.feed(line(1), 0.0)
    assert not receiver.state.failed


def test_an_arduino_restart_starts_a_new_session():
    receiver = connected()
    receiver.feed(b"INFO,starting\r\nINFO,Calibrating\r\n" + line(1), 0.0)
    assert receiver.state.session == 1
    receiver.feed(b"INFO,starting\r\nINFO,Calibrating\r\n", 0.0)
    assert receiver.state.session == 2
    assert receiver.state.sample is None
    assert receiver.state.message == "Calibrating"


def test_a_half_line_from_before_unplugging_is_forgotten():
    receiver = connected()
    receiver.feed(b"JOY,1,", 0.0)
    receiver.disconnected("unplugged")
    assert not receiver.state.connected
    receiver.connected("COM3")
    receiver.feed(line(1), 0.0)
    assert receiver.state.rejected == 0
    assert receiver.state.accepted == 1


def test_an_arduino_restart_clears_an_error():
    receiver = connected()
    receiver.feed(b"ERROR,MPU9250 not found\r\nINFO,starting\r\n", 0.0)
    assert not receiver.state.failed
    assert receiver.state.message == "starting"


def test_the_port_in_use_is_known_only_while_connected():
    receiver = connected()
    assert receiver.state.port == "COM3"
    receiver.disconnected("unplugged")
    assert receiver.state.port == ""
