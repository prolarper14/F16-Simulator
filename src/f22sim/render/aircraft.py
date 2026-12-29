"""An original low-poly stealth-style fighter, built from points in code.

It is inspired by the F-22 but is not a copy of any existing model, and carries no
markings. Only the length (18.9 m) and wingspan (13.6 m) come from published
figures; every other size is estimated by eye.

Points are written (x, s, z): x metres right of the centre line, s metres back from
the nose, z metres up. `at()` turns that into the model's axes: x right, y forward,
z up, with the centre of gravity at zero.
"""

from math import degrees, isfinite

import numpy as np
from panda3d.core import (
    ColorBlendAttrib,
    GeomNode,
    LMatrix4f,
    LQuaternionf,
    LVector3f,
    NodePath,
    TransparencyAttrib,
)

from f22sim.contracts import AircraftState
from f22sim.render.frames import panda_quaternion
from f22sim.render.mesh import Colour, MeshBuilder, Point
from f22sim.render.shaders import LIT_FRAGMENT, LIT_VERTEX, SUN_DIRECTION, make_shader

LENGTH_M = 18.9
WINGSPAN_M = 13.6
_NOSE_Y = 10.4  # the nose is this far ahead of the centre of gravity (estimated)

# Red, green, blue and shine.
_GREY: Colour = (0.40, 0.43, 0.47, 0.30)
_DARK_GREY: Colour = (0.27, 0.295, 0.33, 0.30)
_EDGE: Colour = (0.50, 0.525, 0.56, 0.30)
_BELLY: Colour = (0.50, 0.53, 0.57, 0.25)
_METAL: Colour = (0.20, 0.20, 0.21, 0.55)
_BLACK: Colour = (0.03, 0.03, 0.035, 0.0)
_GLASS: Colour = (0.17, 0.13, 0.07, 1.0)


def at(x: float, s: float, z: float) -> Point:
    return (x, _NOSE_Y - s, z)


# --- wings, tails and fins are all a "Panel" ---

# How thick a panel is, from its front edge (0) to its back edge (1).
_THICKNESS = {0.0: 0.0, 0.07: 0.35, 0.38: 1.0, 0.76: 0.6, 1.0: 0.0}
HINGE = 0.76  # control surfaces start here


class Panel:
    """A flat, four-cornered wing. Points on it are given by two fractions:
    `out` (0 root, 1 tip) and `back` (0 front edge, 1 back edge)."""

    def __init__(self, root_front, root_back, tip_front, tip_back, root_thick, tip_thick) -> None:
        corners = (root_front, root_back, tip_front, tip_back)
        self._corners = [np.array(p, dtype=float) for p in corners]
        self._thick = (root_thick, tip_thick)
        normal = np.cross(self._corners[1] - self._corners[0], self._corners[2] - self._corners[0])
        self._normal = normal / np.linalg.norm(normal)

    def point(self, out: float, back: float, side: float = 0.0) -> Point:
        """`side` is 1 for one skin, -1 for the other, 0 for the middle."""
        root_front, root_back, tip_front, tip_back = self._corners
        front = root_front + (tip_front - root_front) * out
        rear = root_back + (tip_back - root_back) * out
        depth = np.interp(back, list(_THICKNESS), list(_THICKNESS.values()))
        thick = self._thick[0] + (self._thick[1] - self._thick[0]) * out
        return tuple(front + (rear - front) * back + self._normal * side * depth * thick / 2)

    def add_to(self, mesh, out_from, out_to, back_from=0.0, back_to=1.0, colour=_GREY, hinge=None):
        """Add part of the panel to `mesh`. With `hinge`, measure points from there."""
        origin = np.array(hinge if hinge is not None else (0, 0, 0))
        stops = [b for b in _THICKNESS if back_from < b < back_to]
        stops = [back_from, *stops, back_to]

        def corner(out, back, side):
            return tuple(np.array(self.point(out, back, side)) - origin)

        inside = corner((out_from + out_to) / 2, (back_from + back_to) / 2, 0)
        for a, b in zip(stops, stops[1:], strict=False):
            strip = _EDGE if b <= 0.07 else colour
            for side in (1, -1):
                skin = [(out_from, a), (out_to, a), (out_to, b), (out_from, b)]
                mesh.face([corner(o, k, side) for o, k in skin], strip, inside)
            for out in (out_from, out_to):
                rib = [corner(out, a, 1), corner(out, b, 1), corner(out, b, -1), corner(out, a, -1)]
                mesh.face(rib, strip, inside)
        for back in (back_from, back_to):
            end = [corner(out_from, back, 1), corner(out_to, back, 1)]
            end += [corner(out_to, back, -1), corner(out_from, back, -1)]
            mesh.face(end, colour, inside)


def _wing(side: int) -> Panel:
    """`side` is -1 for left and 1 for right."""
    half = WINGSPAN_M / 2
    return Panel(
        at(side * 1.9, 7.7, 0.18),
        at(side * 1.9, 15.4, 0.10),
        at(side * half, 12.3, -0.06),
        at(side * half, 13.9, -0.08),
        0.42,
        0.08,
    )


def _tail(side: int) -> Panel:
    return Panel(
        at(side * 1.95, 14.7, 0.0),
        at(side * 1.95, 18.0, 0.0),
        at(side * 4.55, 17.3, -0.05),
        at(side * 4.55, LENGTH_M, -0.05),
        0.20,
        0.06,
    )


def _fin(side: int) -> Panel:
    return Panel(
        at(side * 1.55, 12.5, 0.45),
        at(side * 1.65, 16.5, 0.30),
        at(side * 2.95, 14.9, 3.15),
        at(side * 2.95, 16.7, 3.10),
        0.24,
        0.08,
    )


# --- the body ---


def _ring(s: float, right_half: list[tuple[float, float]]) -> list[Point]:
    """A symmetric outline from its right half, listed from top centre to bottom centre."""
    right = [at(x, s, z) for x, z in right_half]
    left = [at(-x, s, z) for x, z in reversed(right_half[1:-1])]
    return right + left


def _add_body(mesh: MeshBuilder, cockpit_section: MeshBuilder) -> None:
    # Each row: distance from the nose, then top, shoulder, edge, belly and bottom.
    rings = [
        _ring(0.0, [(0, -0.08), (0.01, -0.08), (0.02, -0.09), (0.01, -0.10), (0, -0.10)]),
        _ring(1.6, [(0, 0.24), (0.24, 0.17), (0.50, -0.09), (0.26, -0.33), (0, -0.36)]),
        _ring(3.4, [(0, 0.48), (0.46, 0.36), (0.88, -0.03), (0.52, -0.53), (0, -0.56)]),
        _ring(5.6, [(0, 0.66), (0.64, 0.54), (1.18, 0.06), (0.80, -0.68), (0, -0.70)]),
        _ring(8.6, [(0, 0.94), (0.95, 0.80), (2.00, 0.24), (1.72, -0.78), (0, -0.80)]),
        _ring(11.8, [(0, 0.88), (1.25, 0.74), (2.10, 0.20), (1.80, -0.76), (0, -0.78)]),
        _ring(14.8, [(0, 0.62), (1.45, 0.52), (2.02, 0.10), (1.70, -0.52), (0, -0.54)]),
        _ring(16.4, [(0, 0.36), (1.45, 0.34), (1.75, 0.02), (1.50, -0.32), (0, -0.34)]),
    ]

    def paint(ring: int, side: int) -> Colour:
        upper = side in (0, 1, 6, 7)
        if ring == 0:
            return _DARK_GREY  # the radar cover
        if not upper:
            return _BELLY
        return _DARK_GREY if side in (0, 7) and ring in (3, 4, 5) else _GREY

    # The part around the pilot is separate, because it is hidden in the cockpit view.
    mesh.loft(rings[:3], paint)
    cockpit_section.loft(rings[2:5], lambda ring, side: paint(ring + 2, side))
    mesh.loft(rings[4:], lambda ring, side: paint(ring + 4, side))
    # A beaver tail between the engines.
    mesh.loft(
        [
            [
                at(-0.16, 16.3, 0.3),
                at(0.16, 16.3, 0.3),
                at(0.16, 16.3, -0.3),
                at(-0.16, 16.3, -0.3),
            ],
            [
                at(-0.10, 17.5, 0.03),
                at(0.10, 17.5, 0.03),
                at(0.1, 17.5, -0.03),
                at(-0.1, 17.5, -0.03),
            ],
        ],
        _DARK_GREY,
    )
    for side in (-1, 1):
        _add_intake(mesh, side)
        # The beam that carries the tail.
        mesh.loft(
            [
                [
                    at(side * x, s, z)
                    for x, z in ((1.3, 0.2), (2.05, 0.12), (2.05, -0.14), (1.3, -0.3))
                ]
                for s in (14.0, 16.4)
            ]
            + [
                [
                    at(side * x, 17.9, z)
                    for x, z in ((1.6, 0.05), (2.0, 0.05), (2.0, -0.07), (1.6, -0.07))
                ]
            ],
            _DARK_GREY,
        )


def _add_intake(mesh: MeshBuilder, side: int) -> None:
    """The air inlet beside the cockpit, with a slanted mouth."""
    mouth = [(0.95, 5.5, 0.30), (2.02, 6.3, 0.22), (1.88, 6.9, -0.68), (0.95, 6.1, -0.74)]
    back = [(0.95, 9.4, 0.60), (2.04, 9.4, 0.24), (1.76, 9.4, -0.79), (0.95, 9.4, -0.79)]
    deep = [(1.10, 7.1, 0.16), (1.88, 7.3, 0.12), (1.76, 7.5, -0.56), (1.10, 7.3, -0.60)]
    mouth, back, deep = ([at(side * x, s, z) for x, s, z in ring] for ring in (mouth, back, deep))
    mesh.loft([mouth, back], lambda ring, i: _GREY if i == 0 else _BELLY, close_ends=False)
    # The inner walls face the middle of the duct, so "inside" is a point beyond each wall.
    middle = np.mean(mouth + deep, axis=0)
    for i in range(4):
        j = (i + 1) % 4
        wall = [mouth[i], mouth[j], deep[j], deep[i]]
        beyond = 2 * np.mean(wall, axis=0) - middle
        mesh.face(wall, (0.13, 0.14, 0.15, 0.0), tuple(beyond))
    mesh.face(deep, _BLACK, tuple(np.mean(deep, axis=0) - (0, 1, 0)))


def _add_canopy(mesh: MeshBuilder) -> None:
    def ring(s, half_width, sill, top):
        shape = [(half_width, sill), (half_width * 0.86, sill + (top - sill) * 0.55)]
        shape += [(half_width * 0.45, sill + (top - sill) * 0.92)]
        right = [at(x, s, z) for x, z in shape]
        left = [at(-x, s, z) for x, z in reversed(shape)]
        return [*right, *left]

    rings = [
        ring(2.75, 0.06, 0.38, 0.42),
        ring(3.5, 0.44, 0.36, 0.80),
        ring(4.4, 0.62, 0.42, 1.12),
        ring(5.4, 0.66, 0.50, 1.22),
        ring(6.6, 0.52, 0.62, 1.10),
        ring(7.8, 0.12, 0.74, 0.90),
    ]
    mesh.loft(rings, _GLASS)


def _nozzle(side: int, hinge: Point) -> MeshBuilder:
    """A flat, wedge-shaped jet nozzle, measured from its hinge."""
    mesh = MeshBuilder()
    x, y, z = hinge

    def box(s, inner, outer, height):
        points = [(inner, height), (outer, height), (outer, -height), (inner, -height)]
        moved = [at(side * px, s, pz) for px, pz in points]
        return [(a - x, b - y, c - z) for a, b, c in moved]

    front, back = box(16.35, 0.20, 1.44, 0.32), box(17.75, 0.26, 1.36, 0.20)
    mesh.loft([front, back], _METAL, close_ends=False)
    deep = box(16.9, 0.30, 1.32, 0.17)
    middle = np.mean(back + deep, axis=0)
    for i in range(4):
        j = (i + 1) % 4
        wall = [back[i], back[j], deep[j], deep[i]]
        mesh.face(wall, _BLACK, tuple(2 * np.mean(wall, axis=0) - middle))
    return mesh


# --- glowing engines ---

_GLOW_VERTEX = """
in vec4 p3d_Vertex;
in vec4 p3d_Color;
uniform mat4 p3d_ModelViewProjectionMatrix;
out vec4 paint;
void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    paint = p3d_Color;
    // Shapes with alpha 0 are flames: they fade away towards their tip, 6 m back.
    if (paint.a < 0.5) paint.a = clamp(1.0 + p3d_Vertex.y / 6.0, 0.0, 1.0);
}
"""
_GLOW_FRAGMENT = """
uniform vec4 glow;
in vec4 paint;
out vec4 colour;
void main() { colour = vec4(paint.rgb * glow.rgb * glow.a * paint.a * paint.a, 1.0); }
"""


def _engine_glow(side: int, hinge: Point) -> tuple[MeshBuilder, MeshBuilder]:
    """The hot plate deep in the nozzle, and the afterburner flame behind it."""
    x, y, z = hinge

    def corner(px, s, pz):
        a, b, c = at(side * px, s, pz)
        return (a - x, b - y, c - z)

    plate = MeshBuilder()
    plate.face(
        [corner(0.3, 16.9, 0.17), corner(1.32, 16.9, 0.17)]
        + [corner(1.32, 16.9, -0.17), corner(0.3, 16.9, -0.17)],
        (1, 1, 1, 1),
        corner(0.8, 16.0, 0),
    )
    flame = MeshBuilder()
    rings = [(17.0, 0.48, 0.16), (18.4, 0.44, 0.15), (20.2, 0.30, 0.10), (22.4, 0.05, 0.02)]
    outline = ((-1, 0), (0, 1), (1, 0), (0, -1))
    flame.loft(
        [[corner(0.81 + a * w, s, b * h) for a, b in outline] for s, w, h in rings],
        (1, 1, 1, 0),
        close_ends=False,
    )
    return plate, flame


def add_glow(parent: NodePath, node: GeomNode, two_sided: bool) -> NodePath:
    """Something that shines. Set its shader input "glow": red, green, blue, strength."""
    glow = parent.attachNewNode(node)
    glow.setShader(make_shader(_GLOW_VERTEX, _GLOW_FRAGMENT))
    # Add light to what is behind, instead of covering it.
    glow.setAttrib(ColorBlendAttrib.make(ColorBlendAttrib.M_add))
    glow.setDepthWrite(False)
    glow.setBin("fixed", 0)
    glow.setTwoSided(two_sided)
    return glow


# --- the finished aircraft ---


def surface_angles(state: AircraftState) -> dict[str, float]:
    """How far each part turns about its hinge, in radians.

    Wing and tail hinges point right and nozzle hinges too: a positive turn moves the
    back edge DOWN. Rudder hinges point up: a positive turn moves the back edge RIGHT.

    Which way must each part move?
    - Nose up:    push the tail down, so tail back edges and nozzles go UP.
    - Roll right: lift the left side, so back edges go down on the left, up on the right.
    - Nose right: push the tail left, so rudder back edges go RIGHT.
    """
    c = state.controls
    return {
        "tail_left": -c.tail_symmetric_rad + c.tail_differential_rad,
        "tail_right": -c.tail_symmetric_rad - c.tail_differential_rad,
        "aileron_left": c.aileron_rad,
        "aileron_right": -c.aileron_rad,
        "flaperon_left": c.flaperon_rad,
        "flaperon_right": c.flaperon_rad,
        "rudder_left": c.rudder_rad,
        "rudder_right": c.rudder_rad,
        "nozzle_left": -c.nozzle_pitch_rad,
        "nozzle_right": -c.nozzle_pitch_rad,
    }


class HingedModel:
    """What every aircraft model here shares: hinged parts, the shadow, and hiding the
    parts around the pilot. The centre of gravity is at the floating origin."""

    def __init__(self, parent: NodePath, shadow_outline: list[tuple[float, float]]) -> None:
        """`shadow_outline` lists (metres forward of the centre of gravity, half width)."""
        self.root = parent.attachNewNode("aircraft")
        self._shape = self.root.attachNewNode("shape")
        self._shape.setShader(make_shader(LIT_VERTEX, LIT_FRAGMENT))
        self.surfaces: dict[str, NodePath] = {}
        self._hinge_axes: dict[str, LVector3f] = {}
        self._around_pilot: list[NodePath] = []
        self._shadow = _make_shadow(parent, shadow_outline)

    def _add_surface(self, name: str, hinge: Point, axis: LVector3f, node: GeomNode) -> NodePath:
        path = self._shape.attachNewNode(node)
        path.setPos(*hinge)
        axis.normalize()
        self.surfaces[name] = path
        self._hinge_axes[name] = axis
        return path

    def _move(self, state: AircraftState, angles_rad: dict[str, float], altitude_m: float) -> None:
        """Turn the aircraft and its hinged parts, and place the shadow. A part whose angle is
        not a number (a fault elsewhere) keeps its last position."""
        self.root.setQuat(panda_quaternion(state.attitude))
        for name, angle_rad in angles_rad.items():
            if not isfinite(angle_rad):
                continue
            turn = LQuaternionf()
            turn.setFromAxisAngle(degrees(angle_rad), self._hinge_axes[name])
            self.surfaces[name].setQuat(turn)
        self._update_shadow(altitude_m)

    def show_outside(self, visible: bool) -> None:
        """From the pilot's seat, the body around the pilot would block the view."""
        for part in self._around_pilot:
            if visible:
                part.show()
            else:
                part.hide()

    def _update_shadow(self, altitude_m: float) -> None:
        strength = 0.45 * (1.0 - altitude_m / 900.0)
        if strength <= 0.0 or altitude_m <= 0.0:
            self._shadow.hide()
            return
        self._shadow.show()
        self._shadow.setShaderInput("darkness", strength)
        self._shadow.setMat(self.root.getMat() * _flatten_onto_ground(altitude_m))


class Aircraft(HingedModel):
    """The F-22-inspired jet."""

    def __init__(self, parent: NodePath) -> None:
        super().__init__(parent, [(_NOSE_Y - s, half) for s, half in _SHADOW_OUTLINE])
        self._glows: list[tuple[NodePath, NodePath]] = []

        body, cockpit_section, canopy = MeshBuilder(), MeshBuilder(), MeshBuilder()
        _add_body(body, cockpit_section)
        _add_canopy(canopy)
        for side, name in ((-1, "left"), (1, "right")):
            self._add_wing(body, side, name)
            self._add_tail(side, name)
            self._add_fin(body, side, name)
            self._add_nozzle(side, name)
        self._shape.attachNewNode(body.node("body"))
        self._around_pilot = [
            self._shape.attachNewNode(canopy.node("canopy")),
            self._shape.attachNewNode(cockpit_section.node("cockpit_section")),
        ]

    def _add_hinged_part(self, name: str, panel: Panel, out_from: float, out_to: float) -> None:
        """A control surface along the back of a panel."""
        ends = [panel.point(out_from, HINGE), panel.point(out_to, HINGE)]
        if name.startswith("rudder"):
            first, second = ends  # root to tip: upwards
        else:
            first, second = sorted(ends)  # left to right
        mesh = MeshBuilder()
        panel.add_to(mesh, out_from, out_to, HINGE, 1.0, _DARK_GREY, hinge=first)
        self._add_surface(name, first, LVector3f(*second) - LVector3f(*first), mesh.node(name))

    def _add_wing(self, body: MeshBuilder, side: int, name: str) -> None:
        wing = _wing(side)
        wing.add_to(body, -0.05, 1.0, 0.0, HINGE)
        wing.add_to(body, -0.05, 0.06, HINGE, 1.0)
        wing.add_to(body, 0.93, 1.0, HINGE, 1.0)
        self._add_hinged_part(f"flaperon_{name}", wing, 0.065, 0.49)
        self._add_hinged_part(f"aileron_{name}", wing, 0.50, 0.925)

    def _add_tail(self, side: int, name: str) -> None:
        """The whole tail turns, about a line pointing straight out of the body."""
        hinge = at(side * 1.95, 16.7, 0.0)
        mesh = MeshBuilder()
        _tail(side).add_to(mesh, 0.0, 1.0, hinge=hinge)
        tail = mesh.node(f"tail_{name}")
        self._add_surface(f"tail_{name}", hinge, LVector3f(1, 0, 0), tail)

    def _add_fin(self, body: MeshBuilder, side: int, name: str) -> None:
        fin = _fin(side)
        fin.add_to(body, 0.0, 1.0, 0.0, HINGE)
        fin.add_to(body, 0.0, 0.10, HINGE, 1.0)
        fin.add_to(body, 0.88, 1.0, HINGE, 1.0)
        self._add_hinged_part(f"rudder_{name}", fin, 0.11, 0.87)

    def _add_nozzle(self, side: int, name: str) -> None:
        hinge = at(side * 0.82, 16.4, 0.0)
        shell = _nozzle(side, hinge).node(f"nozzle_{name}")
        nozzle = self._add_surface(f"nozzle_{name}", hinge, LVector3f(1, 0, 0), shell)
        parts = [
            add_glow(nozzle, mesh.node(f"{part}_{name}"), two_sided=part == "flame")
            for mesh, part in zip(_engine_glow(side, hinge), ("plate", "flame"), strict=True)
        ]
        self._glows.append(tuple(parts))

    def update(self, state: AircraftState, altitude_m: float) -> None:
        self._move(state, surface_angles(state), altitude_m)
        for (plate, flame), power in zip(self._glows, state.engine_power, strict=True):
            dry = min(max(power, 0.0), 1.0)
            afterburner = min(max(power - 1.0, 0.0), 1.0)
            heat = 0.12 + 0.45 * dry + 0.43 * afterburner
            plate.setShaderInput("glow", (1.0, 0.35 + 0.4 * afterburner, 0.10, heat))
            flame.setShaderInput("glow", (1.0, 0.55, 0.28, afterburner))
            if afterburner > 0.01:
                flame.show()
                flame.setSy(0.5 + 0.5 * afterburner)
            else:
                flame.hide()


def _flatten_onto_ground(altitude_m: float) -> LMatrix4f:
    """Slide every point along the sunbeams until it touches the ground.

    A thousandth of the height is kept, because Panda3D must be able to undo the
    matrix and complains about a completely flat one.
    """
    sun = SUN_DIRECTION
    return LMatrix4f(
        1, 0, 0, 0,
        0, 1, 0, 0,
        -sun.x / sun.z, -sun.y / sun.z, 0.001, 0,
        -sun.x / sun.z * altitude_m, -sun.y / sun.z * altitude_m, -altitude_m, 1,
    )  # fmt: skip


_SHADOW_FRAGMENT = """
uniform float darkness;
in vec4 paint;
out vec4 colour;
void main() { colour = vec4(0.03, 0.05, 0.08, darkness); }
"""


# Metres back from the nose, and half the width there.
_SHADOW_OUTLINE = [(0.0, 0.0), (3.4, 0.88), (6.0, 1.9), (7.7, 2.0), (12.3, 6.8), (13.9, 6.8)]
_SHADOW_OUTLINE += [(15.0, 2.6), (15.4, 2.6), (17.3, 4.5), (18.9, 4.5)]


def _make_shadow(parent: NodePath, outline: list[tuple[float, float]]) -> NodePath:
    """A single flat outline, so that no part of the shadow is darkened twice."""
    mesh = MeshBuilder()
    for (y1, w1), (y2, w2) in zip(outline, outline[1:], strict=False):
        strip = [(-w1, y1, 0), (w1, y1, 0), (w2, y2, 0), (-w2, y2, 0)]
        mesh.face(strip, _BLACK, (0, 0, -1))
    shadow = parent.attachNewNode(mesh.node("shadow"))
    shadow.setShader(make_shader(_GLOW_VERTEX, _SHADOW_FRAGMENT))
    shadow.setTransparency(TransparencyAttrib.M_alpha)
    shadow.setTwoSided(True)
    shadow.setBin("background", 20)  # after the ground, before trees and aircraft
    shadow.setDepthTest(False)
    shadow.setDepthWrite(False)
    return shadow
