"""Reads the joystick on a background thread, so the main loop never waits for USB."""

import threading
import time
from collections.abc import Callable

from f22sim.input.ports import Connection
from f22sim.input.receiver import LineReceiver, LinkState

_FIRST_RETRY_S = 0.25
_LONGEST_RETRY_S = 2.0
_CLOSE_TIMEOUT_S = 1.0


class StickReader:
    """Connects, reads, and reconnects for ever until `close()`.

    `open_connection`, `clock` and `wait` can be replaced, so tests need no
    hardware and no real waiting. `wait(seconds)` returns True when it is time to stop.
    """

    def __init__(
        self,
        open_connection: Callable[[], Connection],
        clock: Callable[[], float] = time.perf_counter,
        wait: Callable[[float], bool] | None = None,
    ) -> None:
        self._open_connection = open_connection
        self._clock = clock
        self._stopping = threading.Event()
        self._wait = wait or self._stopping.wait
        self._receiver = LineReceiver()  # used only by the reading thread
        self._lock = threading.Lock()
        self._state = self._receiver.state  # shared with the main thread; needs the lock
        self._thread = threading.Thread(target=self.run, name="joystick", daemon=True)

    @property
    def state(self) -> LinkState:
        with self._lock:
            return self._state

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stopping.set()
        if self._thread.is_alive():
            self._thread.join(_CLOSE_TIMEOUT_S)

    def run(self) -> None:
        """The thread's work. Tests call it directly."""
        retry_s = _FIRST_RETRY_S
        while not self._stopping.is_set():
            accepted_before = self._receiver.state.accepted
            try:
                self._read_until_lost()
            except OSError as error:  # missing, busy or unplugged
                self._receiver.disconnected(str(error))
                self._publish()
            if self._receiver.state.accepted > accepted_before:
                retry_s = _FIRST_RETRY_S  # it worked, so expect it back soon
            if self._wait(retry_s):
                break
            retry_s = min(retry_s * 2, _LONGEST_RETRY_S)

    def _read_until_lost(self) -> None:
        connection = self._open_connection()
        try:
            self._receiver.connected(connection.name)
            self._publish()
            while not self._stopping.is_set():
                data = connection.read()
                if data:
                    self._receiver.feed(data, self._clock())
                    self._publish()
        finally:
            connection.close()

    def _publish(self) -> None:
        with self._lock:
            self._state = self._receiver.state
