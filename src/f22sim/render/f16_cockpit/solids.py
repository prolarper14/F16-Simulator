"""Builds the cockpit's 3D parts. Sizes are in inches, as on the real aircraft.

Positions are measured from the pilot's eye: x right, y forward, z up.
"""

from math import cos, pi, sin

import numpy as np
from panda3d.core import GeomNode, LMatrix4f

from f22sim.render.mesh import make_geom_node

METRES_PER_INCH = 0.0254  # exact by definition

type Vector = tuple[float, float, float]
type Paint = tuple[float, float, float]


class Plane:
    """A flat panel. (u, v) are inches to the right and up on it; `out` is towards the pilot."""

    def __init__(self, origin: Vector, right: Vector, up: Vector) -> None:
        self.origin = np.array(origin, dtype=float)
        self.right = np.array(right, dtype=float) / np.linalg.norm(right)
        up = np.array(up, dtype=float)
        up -= self.right * np.dot(up, self.right)
        self.up = up / np.linalg.norm(up)
        self.out = np.cross(self.right, self.up)

    def at(self, u: float, v: float, out: float = 0.0) -> Vector:
        return tuple(self.origin + self.right * u + self.up * v + self.out * out)

    def place(self, node, u: float, v: float, out: float = 0.0) -> None:
        """Put a node here, with x to the right, z up and -y towards the pilot."""
        position = np.array(self.at(u, v, out)) * METRES_PER_INCH
        node.setMat(
            LMatrix4f(*self.right, 0, *-self.out, 0, *self.up, 0, *position, 1)
        )  # fmt: skip


# The plane used for parts that are placed with Plane.place: they are drawn around zero.
FLAT = Plane((0, 0, 0), (1, 0, 0), (0, 0, 1))


class Solid:
    """Collects faces of one node. `glow` makes a face ignore shade: 1 for a lit lamp."""

    def __init__(self) -> None:
        self._corners: list = []  # three points per triangle
        self._inside: list = []
        self._look: list = []  # red, green, blue, shine for each corner
        self._extra: list = []  # u, v, glow, light for each corner

    def face(self, points, colour: Paint, inside: Vector, shine=0.1, glow=0.0, light=1.0,
             uv=None) -> None:  # fmt: skip
        """`inside` is any point behind the face. `light` below 1 darkens hidden corners."""
        uv = uv or [(0.0, 0.0)] * len(points)
        lights = light if isinstance(light, tuple | list) else [light] * len(points)
        for i in range(1, len(points) - 1):
            pick = (0, i, i + 1)
            self._corners.append([points[k] for k in pick])
            self._inside.append(inside)
            self._look += [(*colour, shine)] * 3
            self._extra += [(*uv[k], glow, lights[k]) for k in pick]

    def loft(self, rings, colour, shine=0.1, light=1.0, closed=True, ends=True) -> None:
        """Skin over a row of outlines. With closed=False the last side is left open."""
        centres = [np.mean(ring, axis=0) for ring in rings]
        lights = light if isinstance(light, tuple | list) else [light] * len(rings)
        sides = len(rings[0]) if closed else len(rings[0]) - 1
        for r in range(len(rings) - 1):
            a, b, inside = rings[r], rings[r + 1], (centres[r] + centres[r + 1]) / 2
            shade = (lights[r], lights[r], lights[r + 1], lights[r + 1])
            for i in range(sides):
                j = (i + 1) % len(a)
                self.face([a[i], a[j], b[j], b[i]], colour, inside, shine, light=shade)
        if ends:
            self.face(rings[0], colour, centres[1], shine, light=lights[0])
            self.face(rings[-1], colour, centres[-2], shine, light=lights[-1])

    def box(self, plane: Plane, u, v, width, height, low, high, colour, shine=0.1, light=1.0):
        """A box standing on a panel, from `low` to `high` inches above it."""
        hw, hh = width / 2, height / 2
        ring = [(u - hw, v - hh), (u + hw, v - hh), (u + hw, v + hh), (u - hw, v + hh)]
        self.loft([[plane.at(*p, h) for p in ring] for h in (low, high)], colour, shine, light)

    def post(self, plane: Plane, u, v, stations, colour, sides=10, shine=0.15, light=1.0,
             lean=(0.0, 0.0)) -> None:  # fmt: skip
        """A round part. `stations` are (height, radius) pairs; `lean` moves the top sideways."""
        top = stations[-1][0] or 1.0
        rings = []
        for height, radius in stations:
            cu, cv = u + lean[0] * height / top, v + lean[1] * height / top
            turns = [2 * pi * i / sides for i in range(sides)]
            rings.append(
                [plane.at(cu + radius * cos(t), cv + radius * sin(t), height) for t in turns]
            )
        self.loft(rings, colour, shine, light)

    def tube(self, points, radius: float, colour, sides=8, shine=0.15, light=1.0) -> None:
        """A bent rod through these points."""
        points = [np.array(p, dtype=float) for p in points]
        rings = []
        side = None
        for i, point in enumerate(points):
            along = points[min(i + 1, len(points) - 1)] - points[max(i - 1, 0)]
            along /= np.linalg.norm(along)
            if side is None:
                other = np.array((0.0, 0.0, 1.0) if abs(along[2]) < 0.8 else (0.0, 1.0, 0.0))
                side = np.cross(along, other)
            side = side - along * np.dot(side, along)
            side /= np.linalg.norm(side)
            across = np.cross(along, side)
            turns = [2 * pi * k / sides for k in range(sides)]
            rings.append([point + radius * (side * cos(t) + across * sin(t)) for t in turns])
        self.loft(rings, colour, shine, light)

    def card(self, plane: Plane, canvas, out=0.0, outline=None, light=1.0, glow=0.0, shine=0.05,
             box=None) -> None:  # fmt: skip
        """Show a drawing on a panel, at its own (u, v) coordinates.

        `outline` cuts it to a shape. `light` may be a function of (u, v). `box` is
        (left, bottom, right, top) of the part to show.
        """
        left, bottom, right, top = box or (
            canvas.left, canvas.top - canvas.height, canvas.left + canvas.width, canvas.top
        )  # fmt: skip
        outline = outline or [(left, bottom), (right, bottom), (right, top), (left, top)]
        uv = [
            ((u - canvas.left) / canvas.width, (v - canvas.top) / canvas.height + 1.0)
            for u, v in outline
        ]
        lights = [light(u, v) for u, v in outline] if callable(light) else light
        points = [plane.at(u, v, out) for u, v in outline]
        middle_u = sum(p[0] for p in outline) / len(outline)
        middle_v = sum(p[1] for p in outline) / len(outline)
        behind = plane.at(middle_u, middle_v, out - 1.0)
        self.face(points, (1.0, 1.0, 1.0), behind, shine, glow, lights, uv)

    def node(self, name: str) -> GeomNode:
        corners = np.array(self._corners, dtype=float)
        a, b, c = corners[:, 0], corners[:, 1], corners[:, 2]
        normals = np.cross(b - a, c - a)
        lengths = np.linalg.norm(normals, axis=1)
        keep = lengths > 1e-9
        normals[keep] /= lengths[keep, None]
        inwards = ((corners.mean(axis=1) - np.array(self._inside)) * normals).sum(axis=1) < 0
        normals[inwards] *= -1
        order = np.arange(len(corners) * 3).reshape(-1, 3)
        order[inwards] = order[inwards][:, [0, 2, 1]]
        return make_geom_node(
            name,
            corners.reshape(-1, 3) * METRES_PER_INCH,
            np.repeat(normals, 3, axis=0),
            self._look,
            order[keep],
            self._extra,
        )
