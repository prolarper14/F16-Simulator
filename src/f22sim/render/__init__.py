"""3D world, aircraft and cameras. Owned by the Graphics role."""

from direct.showbase.ShowBase import ShowBase

from f22sim.contracts import View, ViewSettings
from f22sim.render.world import WorldView

__all__ = ["create_world_view"]


def create_world_view(base: ShowBase, settings: ViewSettings, aircraft: str) -> View:
    """aircraft is the name of its folder in config/aircraft."""
    return WorldView(base, settings, aircraft)
