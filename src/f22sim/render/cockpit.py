"""What the pilot sees of the aircraft: dashboard, sides and canopy frame.

The middle of the view stays clear, because the HUD is drawn there.
"""

from panda3d.core import NodePath

from f22sim.render.aircraft import at
from f22sim.render.mesh import MeshBuilder
from f22sim.render.shaders import LIT_FRAGMENT, LIT_VERTEX, make_shader

EYE = at(0.0, 4.75, 1.02)  # the pilot's head (estimated)

_COVER = (0.085, 0.09, 0.10, 0.05)
_FRAME = (0.16, 0.17, 0.19, 0.15)
_PANEL = (0.05, 0.055, 0.06, 0.1)
_SCREEN = (0.05, 0.17, 0.15, 0.4)


def make_cockpit(aircraft_root: NodePath) -> NodePath:
    mesh = MeshBuilder()
    _add_dashboard(mesh)
    _add_floor(mesh)
    for side in (-1, 1):
        _add_side(mesh, side)
    _add_canopy_bow(mesh)
    cockpit = aircraft_root.attachNewNode(mesh.node("cockpit"))
    cockpit.setShader(make_shader(LIT_VERTEX, LIT_FRAGMENT))
    return cockpit


def _add_dashboard(mesh: MeshBuilder) -> None:
    # A hood that is highest in the middle, with screens on the side facing the pilot.
    def outline(s, lift):
        shape = [
            (-0.52, 0.50),
            (-0.40, 0.70),
            (-0.17, 0.79),
            (0.17, 0.79),
            (0.40, 0.70),
            (0.52, 0.50),
        ]
        return [at(x, s, z + lift) for x, z in shape] + [at(0.52, s, 0.1), at(-0.52, s, 0.1)]

    mesh.loft([outline(3.55, -0.10), outline(4.05, 0.0)], _COVER)
    for x, width in ((-0.27, 0.10), (0.0, 0.12), (0.27, 0.10)):
        screen = [(x - width, 0.44), (x + width, 0.44), (x + width, 0.63), (x - width, 0.63)]
        mesh.face([at(a, 4.06, z) for a, z in screen], _SCREEN, at(x, 3.0, 0.5))


def _add_floor(mesh: MeshBuilder) -> None:
    """Closes the space under the dashboard, for wide views and tall windows."""
    front = [at(-0.7, 4.04, 0.15), at(0.7, 4.04, 0.15), at(0.7, 4.04, -0.4), at(-0.7, 4.04, -0.4)]
    mesh.face(front, _PANEL, at(0, 3.0, 0))
    floor = [at(-0.7, 4.04, -0.4), at(0.7, 4.04, -0.4), at(0.7, 5.6, -0.4), at(-0.7, 5.6, -0.4)]
    mesh.face(floor, _PANEL, at(0, 4.8, -1.0))


def _add_side(mesh: MeshBuilder, side: int) -> None:
    rings = []
    for s, x, z in ((3.45, 0.36, 0.50), (4.3, 0.50, 0.60), (5.6, 0.54, 0.66)):
        corners = [(x, z), (x + 0.09, z - 0.02), (x + 0.09, -0.4), (x, -0.4)]
        rings.append([at(side * a, s, b) for a, b in corners])
    mesh.loft(rings, lambda ring, i: _FRAME if i == 0 else _PANEL)


def _add_canopy_bow(mesh: MeshBuilder) -> None:
    """The arch in front of the pilot."""
    arch = [(0.50, 0.55), (0.49, 0.85), (0.42, 1.08), (0.27, 1.25), (0.09, 1.32)]
    arch += [(-x, z) for x, z in reversed(arch)]
    thick = 0.016
    for (x1, z1), (x2, z2) in zip(arch, arch[1:], strict=False):
        rings = []
        for x, z in ((x1, z1), (x2, z2)):
            outer = 1 + thick / 0.5
            points = [(x, 3.97, z), (x, 4.0, z)]
            points += [(x * outer, 4.0, z + thick), (x * outer, 3.97, z + thick)]
            rings.append([at(*p) for p in points])
        mesh.loft(rings, _FRAME, close_ends=False)
