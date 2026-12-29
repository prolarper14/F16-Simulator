import sys

import stick_monitor


def test_the_monitor_runs_with_the_fake_stick(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["stick_monitor.py", "--fake", "--seconds", "0.3"])
    assert stick_monitor.main() == 0
    output = capsys.readouterr().out
    assert "Trying port: fake joystick" in output
    assert "Connected to fake joystick" in output
    assert "calibrating" in output
    assert all(len(row) <= 79 for row in output.replace("\r", "\n").splitlines())
