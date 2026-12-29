"""Finds and opens the joystick's USB port."""

import re
from typing import Protocol

import serial
from serial.tools import list_ports

# USB maker numbers, from the public USB ID list (http://www.linux-usb.org/usb.ids).
_ARDUINO_MAKERS = {0x2341, 0x2A03}
_ADAPTER_MAKERS = {
    0x1A86,  # QinHeng: the CH340 on most Arduino clones
    0x0403,  # FTDI
    0x10C4,  # Silicon Labs CP210x
    0x067B,  # Prolific PL2303
}
_READ_TIMEOUT_S = 0.05  # also how quickly the reader notices that it should stop


class Connection(Protocol):
    """An open link to a joystick, real or simulated. A lost link raises OSError."""

    name: str  # such as "COM3"

    def read(self) -> bytes:
        """Return the bytes that have arrived. Waits briefly if there are none."""
        ...

    def close(self) -> None: ...


class SerialConnection:
    def __init__(self, port: str, baud: int) -> None:
        self.name = port
        # Opening the port also restarts an Uno. serial.SerialException is an OSError.
        self._serial = serial.Serial(port, baud, timeout=_READ_TIMEOUT_S)

    def read(self) -> bytes:
        first = self._serial.read(1)  # waits until something arrives, or the timeout
        return first + self._serial.read(self._serial.in_waiting)

    def close(self) -> None:
        self._serial.close()


def open_joystick(port: str, baud: int) -> Connection:
    """`port` is "auto" or a name such as "COM3". Raises OSError if it cannot be opened."""
    if port.lower() == "auto":
        port = choose_port(list_ports.comports())
    return SerialConnection(port, baud)


def choose_port(ports) -> str:
    """Pick a real Arduino first, then a common USB-serial adapter, and never anything else.

    Bluetooth and built-in ports have no USB maker number (vid is None).
    """
    arduinos = [p.device for p in ports if p.vid in _ARDUINO_MAKERS]
    adapters = [p.device for p in ports if p.vid in _ADAPTER_MAKERS]
    for group in (arduinos, adapters):
        if group:
            return min(group, key=_port_number)
    raise OSError("No Arduino found on any USB port")


def _port_number(name: str) -> int:
    """So that COM4 comes before COM10."""
    digits = re.search(r"\d+$", name)
    return int(digits[0]) if digits else 0
