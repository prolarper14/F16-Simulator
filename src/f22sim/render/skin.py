"""Smooth curved surfaces, painted by a shader. `mesh.py` makes flat-sided shapes instead.

Shapes are given in the units and axes that aircraft drawings use, all in inches:
    BL (butt line):  distance to the right of the centre line
    s:               distance back from the tip of the nose cone
    WL (water line): height
The file that uses this converts them to the model's axes in metres.
"""

from collections.abc import Callable

import numpy as np
from panda3d.core import GeomNode

from f22sim.render.mesh import make_geom_node

type ToModel = Callable[[np.ndarray], np.ndarray]


def smooth_curve(points: np.ndarray, steps: int, before=None, after=None) -> np.ndarray:
    """A smooth line through `points`, with `steps` pieces between each two.

    `before` and `after` are extra points beyond the ends. They are not drawn, but set
    the direction in which the line starts and ends.
    """
    points = np.asarray(points, dtype=float)
    first = 2 * points[0] - points[1] if before is None else np.asarray(before, dtype=float)
    last = 2 * points[-1] - points[-2] if after is None else np.asarray(after, dtype=float)
    padded = np.vstack([first, points, last])
    gaps = np.maximum(np.linalg.norm(np.diff(padded, axis=0), axis=1), 1e-6)
    slopes = np.diff(padded, axis=0) / gaps[:, None]
    # At each point, lean towards the direction of the shorter neighbouring piece.
    left, right = gaps[:-1, None], gaps[1:, None]
    tangents = (slopes[:-1] * right + slopes[1:] * left) / (left + right)
    line = [points[0]]
    for i in range(len(points) - 1):
        length = gaps[i + 1]
        for t in np.linspace(0, 1, steps + 1)[1:]:
            line.append(
                (2 * t**3 - 3 * t**2 + 1) * points[i]
                + (t**3 - 2 * t**2 + t) * length * tangents[i]
                + (3 * t**2 - 2 * t**3) * points[i + 1]
                + (t**3 - t**2) * length * tangents[i + 1]
            )
    return np.array(line)


def gentle_interpolation(x: np.ndarray, xs, ys) -> np.ndarray:
    """Values between known ones, smooth and without overshooting (Fritsch and Carlson).

    `ys` has one row for each of `xs`; every column is handled separately.
    """
    xs, ys = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
    ys = ys.reshape(len(xs), -1)
    gaps = np.diff(xs)[:, None]
    slopes = np.diff(ys, axis=0) / gaps
    tangents = np.vstack([slopes[:1], np.zeros_like(slopes[1:]), slopes[-1:]])
    before, after = slopes[:-1], slopes[1:]
    w1, w2 = 2 * gaps[1:] + gaps[:-1], gaps[1:] + 2 * gaps[:-1]
    same_way = before * after > 0
    with np.errstate(divide="ignore", invalid="ignore"):
        middle = (w1 + w2) / (w1 / before + w2 / after)
    tangents[1:-1] = np.where(same_way, middle, 0.0)
    x = np.atleast_1d(np.asarray(x, dtype=float))
    i = np.clip(np.searchsorted(xs, x, side="right") - 1, 0, len(xs) - 2)
    gap = gaps[i]
    t = np.clip((x - xs[i])[:, None] / gap, 0, 1)
    return (
        (2 * t**3 - 3 * t**2 + 1) * ys[i]
        + (t**3 - 2 * t**2 + t) * gap * tangents[i]
        + (3 * t**2 - 2 * t**3) * ys[i + 1]
        + (t**3 - t**2) * gap * tangents[i + 1]
    )


class SkinBuilder:
    """Collects grids of points and turns them into one smooth, painted shape."""

    def __init__(self, to_model: ToModel, hinge=(0.0, 0.0, 0.0)) -> None:
        """`hinge` (model axes, metres) becomes the origin of a moving part."""
        self._to_model = to_model
        self._hinge = np.array(hinge, dtype=float)
        self._points: list[np.ndarray] = []
        self._normals: list[np.ndarray] = []
        self._colours: list[np.ndarray] = []
        self._paint: list[np.ndarray] = []
        self._triangles: list[np.ndarray] = []
        self._count = 0

    def grid(
        self,
        points,
        inside,
        kind: int = 0,
        colour=(1, 1, 1, 0.3),
        paint=None,
        seen_from_inside: bool = False,
    ) -> None:
        """A sheet through rows and columns of points (rows, columns, 3), in inches.

        `inside` is a point behind the sheet, or one for each row; it decides which face
        is the front, unless the sheet is seen from the inside. `kind` chooses the pattern
        of paint. `paint` replaces the three numbers, normally the position, that the
        pattern is made from.
        """
        points = np.asarray(points, dtype=float)
        rows, columns = points.shape[:2]
        model = self._to_model(points) - self._hinge
        numbers = np.arange(rows * columns).reshape(rows, columns)
        a, b = numbers[:-1, :-1].ravel(), numbers[:-1, 1:].ravel()
        c, d = numbers[1:, 1:].ravel(), numbers[1:, :-1].ravel()
        triangles = np.vstack([np.column_stack([a, b, c]), np.column_stack([a, c, d])])

        flat = model.reshape(-1, 3)
        corners = flat[triangles]
        faces = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
        behind = self._to_model(np.broadcast_to(inside, (rows, 3))) - self._hinge
        behind = np.repeat(behind, columns, axis=0)[triangles[:, 0]]
        faces_in = np.sum(faces * (corners.mean(axis=1) - behind)) < 0
        if faces_in != seen_from_inside:
            triangles, faces = triangles[:, ::-1], -faces
        solid = np.linalg.norm(faces, axis=1) > 1e-9
        triangles, faces = triangles[solid], faces[solid]

        normals = np.zeros_like(flat)
        for corner in range(3):
            np.add.at(normals, triangles[:, corner], faces)
        # Points at the same place share one normal: at the tip of a cone, and where a
        # closed tube meets itself.
        _, same = np.unique(np.round(flat, 5), axis=0, return_inverse=True)
        shared = np.zeros((same.max() + 1, 3))
        np.add.at(shared, same.ravel(), normals)
        normals = shared[same.ravel()]
        lengths = np.linalg.norm(normals, axis=1, keepdims=True)
        normals = np.where(lengths > 1e-12, normals / np.maximum(lengths, 1e-12), (0, 0, 1))

        self._points.append(flat)
        self._normals.append(normals)
        self._colours.append(np.broadcast_to(np.asarray(colour, float), (len(flat), 4)))
        pattern = points if paint is None else np.asarray(paint, dtype=float)
        kinds = np.full((len(flat), 1), float(kind))
        self._paint.append(np.hstack([pattern.reshape(-1, 3), kinds]))
        self._triangles.append(triangles + self._count)
        self._count += len(flat)

    @property
    def count(self) -> int:
        """How many corners there are so far."""
        return self._count

    def join_smoothly(self, since: int) -> None:
        """Hide the seams between all sheets added after the count was `since`: corners at
        the same place get the same normal."""
        points, normals = np.vstack(self._points), np.vstack(self._normals)
        _, same = np.unique(np.round(points[since:], 5), axis=0, return_inverse=True)
        shared = np.zeros((same.max() + 1, 3))
        np.add.at(shared, same.ravel(), normals[since:])
        shared /= np.maximum(np.linalg.norm(shared, axis=1, keepdims=True), 1e-12)
        normals[since:] = shared[same.ravel()]
        self._points, self._normals = [points], [normals]

    def slab(self, top, bottom, kind: int = 0, colour=(1, 1, 1, 0.3)) -> None:
        """Two sheets of the same shape, joined around their edges."""
        top, bottom = np.asarray(top, dtype=float), np.asarray(bottom, dtype=float)
        through = (bottom - top).mean(axis=1)
        self.grid(top, top.mean(axis=1) + 2 * through, kind, colour)
        self.grid(bottom, bottom.mean(axis=1) - 2 * through, kind, colour)
        centre = ((top + bottom) / 2).reshape(-1, 3).mean(axis=0)
        for pick in (np.s_[0], np.s_[-1], np.s_[:, 0], np.s_[:, -1]):
            self.grid(np.stack([top[pick], bottom[pick]]), centre, kind, colour)

    def node(self, name: str) -> GeomNode:
        return make_geom_node(
            name,
            np.vstack(self._points),
            np.vstack(self._normals),
            np.vstack(self._colours),
            np.vstack(self._triangles),
            np.vstack(self._paint),
        )
