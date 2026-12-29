"""HUD and menus. Owned by the UI role."""

from direct.showbase.ShowBase import ShowBase
from panda3d.core import NodePath

from f22sim.contracts import HudGlass, ViewFrame
from f22sim.ui.hud import Hud
from f22sim.ui.messages import Messages

__all__ = ["create_ui"]


class Ui:
    def __init__(self, base: ShowBase, glass: HudGlass | None) -> None:
        self._base = base
        self._messages = Messages(base)
        self._hud = Hud(glass) if glass else None
        self.hud = self._hud.node if self._hud else NodePath("hud")
        self._window_height = 0

    @property
    def hud_is_seen(self) -> bool:
        """The cockpit, and all that is attached to it, is hidden in the outside view."""
        return self._hud is not None and self.hud.hasParent() and not self.hud.isHidden()

    def update(self, frame: ViewFrame) -> None:
        seen = self.hud_is_seen
        if self._hud:
            height = self._base.win.getYSize() if self._base.win else 0
            if height and height != self._window_height:
                self._window_height = height
                self._hud.set_window_height(height)
            self._hud.update(frame.snapshot)
        self._messages.update(frame, seen)


def create_ui(base: ShowBase, glass: HudGlass | None) -> Ui:
    """The result is a View whose `hud` node holds the symbols for the cockpit's glass.

    `app` attaches that node to the pilot's eye. glass is None if the aircraft has no HUD glass.
    """
    return Ui(base, glass)
