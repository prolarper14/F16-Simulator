"""Turns bytes from the joystick into the newest sample and a link state."""

from dataclasses import dataclass, replace

from f22sim.contracts import StickSample
from f22sim.input.protocol import parse_sample

# Longer than any real line. Without a limit, endless rubbish would fill the memory.
_MAX_LINE_BYTES = 200


@dataclass(frozen=True, slots=True)
class LinkState:
    """What is known about the joystick connection at one moment."""

    connected: bool = False  # the port is open
    port: str = ""  # the port in use, such as "COM3"
    session: int = 0  # goes up at each connection or restart; the stick is then centred again
    sample: StickSample | None = None  # newest valid one in this session
    failed: bool = False  # the firmware's last word was an ERROR line
    message: str = ""  # newest progress or problem, for people to read
    accepted: int = 0  # valid JOY lines since the program started
    rejected: int = 0  # damaged or unknown lines since the program started


class LineReceiver:
    """Joins bytes into lines and updates `state`. Knows nothing about threads or ports."""

    def __init__(self) -> None:
        self.state = LinkState()
        self._unfinished = b""

    def connected(self, port: str) -> None:
        self._unfinished = b""
        self.state = replace(self.state, port=port)
        self._start_session("Waiting for the joystick")

    def disconnected(self, reason: str) -> None:
        self.state = replace(
            self.state, connected=False, port="", sample=None, failed=False, message=reason
        )

    def feed(self, data: bytes, now_s: float) -> None:
        *lines, self._unfinished = (self._unfinished + data).split(b"\n")
        for line in lines:
            self._read_line(line.rstrip(b"\r"), now_s)
        if len(self._unfinished) > _MAX_LINE_BYTES:
            self._unfinished = b""
            self._reject()

    def _read_line(self, raw: bytes, now_s: float) -> None:
        if not raw:
            return
        try:
            line = raw.decode("ascii")
        except UnicodeDecodeError:
            self._reject()
            return

        if line.startswith("INFO,"):
            # Progress after samples or an error means that the Arduino restarted.
            if self.state.sample is not None or self.state.failed:
                self._start_session("")
            self.state = replace(self.state, message=line.removeprefix("INFO,"))
        elif line.startswith("ERROR,"):
            self.state = replace(self.state, failed=True, message=line.removeprefix("ERROR,"))
        elif sample := parse_sample(line, now_s):
            self.state = replace(
                self.state, sample=sample, failed=False, accepted=self.state.accepted + 1
            )
        else:
            self._reject()

    def _start_session(self, message: str) -> None:
        self.state = replace(
            self.state,
            connected=True,
            session=self.state.session + 1,
            sample=None,
            failed=False,
            message=message,
        )

    def _reject(self) -> None:
        self.state = replace(self.state, rejected=self.state.rejected + 1)
