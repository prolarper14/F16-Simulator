"""The sky dome, and a layer of puffy clouds that shows speed at high altitude."""

from math import ceil

import numpy as np
from panda3d.core import LVector3f, NodePath

from f22sim.contracts import Vector3
from f22sim.render.frames import split_into_cells
from f22sim.render.mesh import make_geom_node
from f22sim.render.quality import Quality
from f22sim.render.shaders import SKY_FRAGMENT, SKY_VERTEX, make_shader

CLOUD_SQUARE_M = 12_000.0
CLOUD_BASE_M = 1900.0
_CLOUDS_PER_SQUARE = 11
_DOME_RADIUS_M = 1000.0  # any size works: the dome is drawn first, behind everything

_CLOUD_VERTEX = """
in vec4 p3d_Vertex;
in vec3 p3d_Normal;
in vec4 anchor;  // the middle of the cloud: x, y, 0, 0
uniform float cloud_distance;
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelMatrix;
out vec3 position;
out vec3 normal;
void main() {
    // Distant clouds shrink to nothing, so none appears or vanishes suddenly.
    vec4 middle = vec4(anchor.xyz, 1.0);
    float far = distance((p3d_ModelMatrix * middle).xyz, camera_position) / cloud_distance;
    vec4 local = mix(p3d_Vertex, middle, smoothstep(0.6, 1.0, far));
    gl_Position = p3d_ModelViewProjectionMatrix * local;
    position = (p3d_ModelMatrix * local).xyz;
    normal = p3d_Normal;
}
"""
_CLOUD_FRAGMENT = """
in vec3 position;
in vec3 normal;
out vec4 colour;
void main() {
    // Close to the camera, leave out more and more pixels. This looks see-through
    // without the cost of real transparency.
    float d = distance(position, camera_position);
    float solid = smoothstep(60.0, 500.0, d);
    vec2 pixel = floor(gl_FragCoord.xy);
    float dots = fract(52.9829189 * fract(dot(pixel, vec2(0.06711056, 0.00583715))));
    if (solid <= dots) discard;
    vec3 n = normalize(normal);
    float sun = 0.5 + 0.5 * dot(n, sun_direction);
    vec3 lit = mix(vec3(0.66, 0.71, 0.79), vec3(1.0, 0.985, 0.955), smoothstep(0.15, 0.8, sun));
    colour = vec4(add_haze(lit, position), 1.0);
}
"""


class Sky:
    def __init__(self, parent: NodePath, quality: Quality) -> None:
        self._dome = parent.attachNewNode(_dome())
        self._dome.setShader(make_shader(SKY_VERTEX, SKY_FRAGMENT))
        self._dome.setBin("background", 0)
        self._dome.setDepthTest(False)
        self._dome.setDepthWrite(False)

        self._clouds = parent.attachNewNode("clouds")
        self._clouds.setShader(make_shader(_CLOUD_VERTEX, _CLOUD_FRAGMENT))
        self._clouds.setShaderInput("cloud_distance", quality.cloud_distance_m)
        square = NodePath(_cloud_square(quality.cloud_roundness))
        reach = ceil(quality.cloud_distance_m / CLOUD_SQUARE_M)
        for i in range(-reach, reach + 1):
            for j in range(-reach, reach + 1):
                gap = np.hypot(max(abs(i) - 1, 0), max(abs(j) - 1, 0)) * CLOUD_SQUARE_M
                if gap < quality.cloud_distance_m:
                    tile = self._clouds.attachNewNode("square")
                    square.instanceTo(tile)
                    tile.setPos(i * CLOUD_SQUARE_M, j * CLOUD_SQUARE_M, 0)

    def update(self, position_ned_m: Vector3, camera_position: LVector3f) -> None:
        self._dome.setPos(camera_position)
        self._clouds.setPos(cloud_position(position_ned_m))


def cloud_position(position_ned_m: Vector3) -> LVector3f:
    """Like the trees: the layer moves with the aircraft in whole squares."""
    north, east, down = position_ned_m
    return LVector3f(
        -split_into_cells(east, CLOUD_SQUARE_M)[1],
        -split_into_cells(north, CLOUD_SQUARE_M)[1],
        CLOUD_BASE_M + down,
    )


def ball(roundness: int) -> tuple[np.ndarray, np.ndarray]:
    """A ball of triangles with radius 1. Each extra roundness splits every triangle in four."""
    g = (1 + 5**0.5) / 2
    points = [(-1, g, 0), (1, g, 0), (-1, -g, 0), (1, -g, 0), (0, -1, g), (0, 1, g)]
    points += [(0, -1, -g), (0, 1, -g), (g, 0, -1), (g, 0, 1), (-g, 0, -1), (-g, 0, 1)]
    triangles = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4)]
    triangles += [(11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8)]
    triangles += [(3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    points = [np.array(p) / np.hypot(1, g) for p in points]
    for _ in range(roundness):
        middles: dict[tuple[int, int], int] = {}

        def middle(a, b, middles=middles):
            key = (min(a, b), max(a, b))
            if key not in middles:
                between = points[a] + points[b]
                points.append(between / np.linalg.norm(between))
                middles[key] = len(points) - 1
            return middles[key]

        finer = []
        for a, b, c in triangles:
            ab, bc, ca = middle(a, b), middle(b, c), middle(c, a)
            finer += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        triangles = finer
    return np.array(points), np.array(triangles)


def _dome():
    points, triangles = ball(2)
    inwards = triangles[:, ::-1]  # we look at it from the inside
    colours = np.ones((len(points), 4))
    return make_geom_node("sky", points * _DOME_RADIUS_M, -points, colours, inwards)


def _cloud_square(roundness: int):
    """Clouds made of overlapping balls with flat undersides."""
    rng = np.random.default_rng(31)
    ball_points, ball_triangles = ball(roundness)
    points, normals, triangles, middles = [], [], [], []
    count = 0
    for _ in range(_CLOUDS_PER_SQUARE):
        centre = rng.uniform(0, CLOUD_SQUARE_M, 2)
        size = rng.uniform(140, 420)
        direction = rng.uniform(0, np.pi)
        for _ in range(int(rng.integers(5, 9))):
            along = rng.uniform(-1.6, 1.6) * size
            across = rng.uniform(-0.6, 0.6) * size
            x = centre[0] + along * np.cos(direction) - across * np.sin(direction)
            y = centre[1] + along * np.sin(direction) + across * np.cos(direction)
            # Balls near the middle are bigger, which gives a heaped shape.
            radius = size * rng.uniform(0.6, 0.95) * (1.1 - 0.32 * abs(along) / size)
            shape = ball_points * radius * (1.15, 1.15, 0.72)
            shape[:, 2] = np.maximum(shape[:, 2], -0.16 * radius) + 0.16 * radius
            points.append(shape + (x, y, 0))
            normals.append(ball_points)
            middles.append(np.tile((*centre, 0.0, 0.0), (len(shape), 1)))
            triangles.append(ball_triangles + count)
            count += len(ball_points)
    points = np.concatenate(points)
    colours = np.ones((len(points), 4))
    return make_geom_node(
        "clouds",
        points,
        np.concatenate(normals),
        colours,
        np.concatenate(triangles),
        np.concatenate(middles),
    )
