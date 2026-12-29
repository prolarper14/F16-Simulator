"""The Panda3D window and keyboard."""

from dataclasses import asdict
from pathlib import Path

from direct.showbase.ShowBase import ShowBase
from panda3d.core import ButtonHandle, ButtonRegistry, ModifierButtons, loadPrcFileData

from f22sim.app.keys import KeyTracker
from f22sim.contracts import ConfigError, KeySettings, WindowSettings


def check_key_names(path: Path, settings: KeySettings) -> None:
    """Reject names that Panda3D would never report, such as "esc" or "P"."""
    for action, key in asdict(settings).items():
        known = ButtonRegistry.ptr().findButton(key) != ButtonHandle.none()
        if not known or key != key.lower():
            raise ConfigError(f"{path}: keys.{action} is '{key}', which is not a known key name")


class Window(ShowBase):
    def __init__(
        self, settings: WindowSettings, keyboard: KeyTracker, offscreen: bool = False
    ) -> None:
        self.closing = False
        self._keyboard = keyboard
        options = {
            "window-title": "F-22-inspired flight simulator",
            "win-size": f"{settings.width} {settings.height}",
            "fullscreen": int(settings.fullscreen),
            "sync-video": int(settings.vsync),
            "show-frame-rate-meter": int(settings.show_frame_rate and not offscreen),
            "audio-library-name": "null",  # no sound until M7
        }
        text = "\n".join(f"{name} {value}" for name, value in options.items())
        loadPrcFileData("f22sim", text)
        super().__init__(windowType="offscreen" if offscreen else "onscreen")
        self.disableMouse()  # Panda3D's default mouse camera control
        self._connect_keys()

    def _connect_keys(self) -> None:
        # Without this, holding Shift turns "q" into "shift-q" and the rudder stops working.
        if self.mouseWatcherNode:
            self.mouseWatcherNode.setModifierButtons(ModifierButtons())
        for thrower in self.buttonThrowers or []:
            thrower.node().setModifierButtons(ModifierButtons())
        for key in self._keyboard.keys:
            self.accept(key, self._keyboard.key_down, [key])
            self.accept(f"{key}-up", self._keyboard.key_up, [key])

    def windowEvent(self, win) -> None:
        """Panda3D calls this when the window is moved, resized, closed or loses focus."""
        super().windowEvent(win)
        if win == self.win and not win.getProperties().getForeground():
            self._keyboard.release_all()  # no key-up arrives after Alt+Tab

    def finalizeExit(self) -> None:
        """Let the main loop finish. Panda3D would stop Python on the spot."""
        self.closing = True
