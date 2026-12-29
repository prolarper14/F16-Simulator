"""Builds 3D shapes from lists of points."""

import numpy as np
from panda3d.core import (
    Geom,
    GeomNode,
    GeomTriangles,
    GeomVertexArrayFormat,
    GeomVertexData,
    GeomVertexFormat,
    InternalName,
)

type Point = tuple[float, float, float]
type Colour = tuple[float, float, float, float]


def make_geom_node(name, points, normals, colours, triangles, anchors=None) -> GeomNode:
    """Turn arrays (one row per corner; three corner numbers per triangle) into a node.

    `anchors` is an optional extra row of four numbers per corner, for our shaders.
    """
    columns = [
        ("vertex", points, 3, Geom.C_point),
        ("normal", normals, 3, Geom.C_normal),
        ("color", colours, 4, Geom.C_other),
    ]
    if anchors is not None:
        columns.append(("anchor", anchors, 4, Geom.C_other))

    layout = GeomVertexFormat()
    for column, _, width, kind in columns:
        layout.addArray(
            GeomVertexArrayFormat(InternalName.make(column), width, Geom.NT_float32, kind)
        )
    data = GeomVertexData(name, GeomVertexFormat.registerFormat(layout), Geom.UH_static)
    data.uncleanSetNumRows(len(points))
    for i, (_, values, _, _) in enumerate(columns):
        block = np.ascontiguousarray(values, dtype=np.float32)
        data.modifyArrayHandle(i).copyDataFrom(block.tobytes())

    primitive = GeomTriangles(Geom.UH_static)
    primitive.setIndexType(Geom.NT_uint32)
    corners = np.ascontiguousarray(triangles, dtype=np.uint32).reshape(-1)
    index_data = primitive.modifyVertices()
    index_data.uncleanSetNumRows(len(corners))
    index_data.modifyHandle().copyDataFrom(corners.tobytes())

    geom = Geom(data)
    geom.addPrimitive(primitive)
    node = GeomNode(name)
    node.addGeom(geom)
    return node


class MeshBuilder:
    """Collects flat faces. Each face gets its own corners, for a crisp low-poly look."""

    def __init__(self) -> None:
        self._points: list[np.ndarray] = []
        self._normals: list[np.ndarray] = []
        self._colours: list[Colour] = []
        self.triangles: list[tuple[int, int, int]] = []

    @property
    def points(self) -> np.ndarray:
        return np.array(self._points)

    def face(self, corners: list[Point], colour: Colour, inside: Point) -> None:
        """Add a flat face. `inside` is any point behind it.

        Graphics cards draw only the front of a face, decided by the order of its
        corners. Using `inside` to pick the order means no face can be inside out.
        """
        for i in range(1, len(corners) - 1):
            self._triangle([corners[0], corners[i], corners[i + 1]], colour, inside)

    def _triangle(self, corners, colour, inside) -> None:
        a, b, c = (np.array(p, dtype=float) for p in corners)
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-9:
            return  # two corners are the same point: nothing to draw
        normal /= length
        if np.dot(normal, (a + b + c) / 3 - np.array(inside)) < 0:
            b, c, normal = c, b, -normal
        first = len(self._points)
        self._points += [a, b, c]
        self._normals += [normal] * 3
        self._colours += [colour] * 3
        self.triangles.append((first, first + 1, first + 2))

    def loft(self, rings: list[list[Point]], colour, close_ends: bool = True) -> None:
        """Join a row of outlines, like skin over the ribs of a hull.

        `colour` is one colour, or a function of (ring number, side number).
        """
        pick = colour if callable(colour) else lambda ring, side: colour
        centres = [tuple(np.mean(ring, axis=0)) for ring in rings]
        for r in range(len(rings) - 1):
            here, there = rings[r], rings[r + 1]
            inside = tuple(np.mean([centres[r], centres[r + 1]], axis=0))
            for i in range(len(here)):
                j = (i + 1) % len(here)
                self.face([here[i], here[j], there[j], there[i]], pick(r, i), inside)
        if close_ends:
            self.face(rings[0], pick(0, 0), centres[1])
            self.face(rings[-1], pick(len(rings) - 2, 0), centres[-2])

    def node(self, name: str) -> GeomNode:
        return make_geom_node(name, self._points, self._normals, self._colours, self.triangles)
