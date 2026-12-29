"""The ground and what stands on it: farmland, forests, lakes, trees and houses.

The ground is perfectly flat at altitude 0, exactly as physics assumes, so what you
see always agrees with your height. Trees (up to about 20 m) and houses are only
scenery: physics does not know about them.

Nothing is loaded or built while flying, so new land cannot cause a pause:
- The ground is one large disc that stays under the aircraft. Its *pictures* slide
  as the aircraft moves, so it never ends.
- One square of trees and houses is repeated around the aircraft. The graphics card
  hides each tree that does not stand on forest or hedge.
"""

from math import ceil, cos, pi, radians, sin

import numpy as np
from panda3d.core import LVector3f, LVector4f, NodePath

from f22sim.contracts import Vector3
from f22sim.render.frames import split_into_cells
from f22sim.render.mesh import make_geom_node
from f22sim.render.quality import Quality
from f22sim.render.shaders import make_shader
from f22sim.render.textures import FIELD_TILE_M, field_pixels, make_texture, noise_pixels

GROUND_RADIUS_M = 400_000.0
SQUARE_M = 1000.0  # size of one repeated square of trees and houses

# Every picture on the ground: the distance after which it repeats, and its turn in
# degrees. The sizes do not divide into each other, so the whole does not repeat
# visibly.
LAYERS = {
    "fields_a": (FIELD_TILE_M, 0.0),
    "fields_b": (FIELD_TILE_M * 1.13, 34.0),
    "regions": (67_000.0, 12.0),
    "patches": (6_100.0, 71.0),
    "detail": (310.0, 25.0),
    "grain": (43.0, 50.0),
}


def layer_offset(north_m: float, east_m: float, size_m: float, turn_deg: float):
    """Which point of a repeating picture is under the aircraft: two numbers, 0 to 1.

    Worked out in Python's precise numbers, so it is as exact 1000 km away as at home.
    """
    c, s = cos(radians(turn_deg)), sin(radians(turn_deg))
    across = c * east_m - s * north_m
    along = s * east_m + c * north_m
    return tuple(split_into_cells(v, size_m)[1] / size_m for v in (across, along))


def _layer_code() -> str:
    """Shader functions such as uv_detail(p), which find a spot in each picture."""
    lines = []
    for name, (size_m, turn_deg) in LAYERS.items():
        c, s = cos(radians(turn_deg)), sin(radians(turn_deg))
        lines.append(f"uniform vec4 offset_{name};")
        lines.append(
            f"vec2 uv_{name}(vec2 p) {{ return vec2({c:.8f} * p.x - {s:.8f} * p.y, "
            f"{s:.8f} * p.x + {c:.8f} * p.y) / {size_m:.4f} + offset_{name}.xy; }}"
        )
    return "\n".join(lines)


# Decides what covers the ground at a spot. The ground and the trees both use it, so
# they always agree. p is metres east and north of the aircraft.
_LAND = (
    _layer_code()
    + """
uniform sampler2D fields;
uniform sampler2D noise;

struct Land { vec3 colour; float trees; float water; float village; };

Land land_at(vec4 field_a, vec4 field_b, vec4 region, vec4 patches) {
    Land land;
    float which = smoothstep(-0.01, 0.01, region.b + 0.25 * (patches.b - 0.5) - 0.5);
    vec4 field = mix(field_a, field_b, which);
    float forest = smoothstep(-0.012, 0.012, region.r + 0.42 * (patches.r - 0.5) - 0.68);
    float lake = region.g + 0.10 * (patches.g - 0.5);
    float shore = smoothstep(0.914, 0.922, lake);
    land.water = smoothstep(0.922, 0.925, lake);
    land.village = smoothstep(0.90, 0.93, patches.a) * (1.0 - forest) * (1.0 - shore);
    land.trees = max(forest, field.a) * (1.0 - shore) * (1.0 - land.village);

    vec3 farmland = field.rgb * mix(vec3(0.88, 0.97, 0.90), vec3(1.10, 1.02, 0.94), region.a);
    vec3 forest_colour = vec3(0.145, 0.225, 0.105) * (0.80 + 0.45 * patches.g);
    land.colour = mix(farmland, forest_colour, forest);
    land.colour = mix(land.colour, vec3(0.43, 0.45, 0.34), land.village * 0.7);
    land.colour = mix(land.colour, vec3(0.60, 0.56, 0.43), shore);
    return land;
}
"""
)

_GROUND_VERTEX = """
in vec4 p3d_Vertex;
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelMatrix;
out vec3 position;
void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    position = (p3d_ModelMatrix * p3d_Vertex).xyz;
}
"""
_GROUND_FRAGMENT = """
in vec3 position;
out vec4 colour;
void main() {
    vec2 p = position.xy;
    Land land = land_at(texture(fields, uv_fields_a(p)), texture(fields, uv_fields_b(p)),
                        texture(noise, uv_regions(p)), texture(noise, uv_patches(p)));
    // Far away these two average out to 1, so they only show close up.
    float detail = 0.80 + 0.40 * texture(noise, uv_detail(p)).r;
    float grain = 0.82 + 0.36 * texture(noise, uv_grain(p)).g;
    vec3 lit = land.colour * detail * grain * sunlight(vec3(0.0, 0.0, 1.0));

    vec3 ray = normalize(position - camera_position);
    if (land.water > 0.0) {
        vec3 mirrored = vec3(ray.xy, -ray.z);
        float shallow_angle = pow(1.0 - mirrored.z, 4.0);
        vec3 water = mix(vec3(0.06, 0.15, 0.20), sky_colour(mirrored), 0.15 + 0.7 * shallow_angle);
        water += vec3(1.0, 0.9, 0.7) * pow(max(dot(mirrored, sun_direction), 0.0), 300.0);
        lit = mix(lit, water, land.water);
    }
    vec3 hazy = add_haze(lit, position);
    // The disc has an edge: melt it into the sky.
    float edge = smoothstep(0.35, 0.95, length(p) / GROUND_RADIUS);
    colour = vec4(mix(hazy, sky_colour(ray), edge), 1.0);
}
""".replace("GROUND_RADIUS", f"{GROUND_RADIUS_M:.1f}")

# `anchor` is the foot of the tree or house: x, y, a random number, and 1 for a house.
_SCENERY_VERTEX = """
in vec4 p3d_Vertex;
in vec3 p3d_Normal;
in vec4 p3d_Color;
in vec4 anchor;
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelMatrix;
uniform float scenery_distance;
out vec3 position;
out vec3 normal;
out vec3 paint;
void main() {
    vec3 foot = (p3d_ModelMatrix * vec4(anchor.xy, 0.0, 1.0)).xyz;
    vec4 region = textureLod(noise, uv_regions(foot.xy), 0.0);
    vec4 patches = textureLod(noise, uv_patches(foot.xy), 0.0);
    Land land = land_at(textureLod(fields, uv_fields_a(foot.xy), 0.0),
                        textureLod(fields, uv_fields_b(foot.xy), 0.0), region, patches);
    float wanted = anchor.w > 0.5 ? land.village : land.trees;
    float size = step(0.5, wanted);
    // Shrink with distance instead of vanishing suddenly.
    size *= 1.0 - smoothstep(0.65, 1.0, distance(foot, camera_position) / scenery_distance);
    vec4 local = vec4(vec3(anchor.xy, 0.0) + (p3d_Vertex.xyz - vec3(anchor.xy, 0.0)) * size, 1.0);
    gl_Position = p3d_ModelViewProjectionMatrix * local;
    position = (p3d_ModelMatrix * local).xyz;
    normal = p3d_Normal;
    paint = p3d_Color.rgb;
}
"""
_SCENERY_FRAGMENT = """
in vec3 position;
in vec3 normal;
in vec3 paint;
out vec4 colour;
void main() {
    colour = vec4(add_haze(paint * sunlight(normalize(normal)), position), 1.0);
}
"""


class Land:
    def __init__(self, parent: NodePath, quality: Quality) -> None:
        self._scenery_distance_m = quality.tree_distance_m
        self._root = parent.attachNewNode("land")
        size = quality.ground_texture_px
        fields = make_texture("fields", field_pixels(size, seed=22), quality.sharpness)
        noise = make_texture("noise", noise_pixels(512, 1.7, seed=5), quality.sharpness)
        self._root.setShaderInput("fields", fields)
        self._root.setShaderInput("noise", noise)

        self._ground = self._root.attachNewNode(_ground_disc())
        self._ground.setShader(make_shader(_GROUND_VERTEX, _GROUND_FRAGMENT, _LAND))
        # Everything else stands on the ground, so simply draw the ground first. The
        # depth buffer is not precise enough to sort things lying on it far away.
        self._ground.setBin("background", 10)
        self._ground.setDepthTest(False)
        self._ground.setDepthWrite(False)

        self._scenery = self._root.attachNewNode("scenery")
        self._scenery.setShader(make_shader(_SCENERY_VERTEX, _SCENERY_FRAGMENT, _LAND))
        self._scenery.setShaderInput("scenery_distance", self._scenery_distance_m)
        square = NodePath(_scenery_square(quality.tree_spacing_m))
        reach = ceil(self._scenery_distance_m / SQUARE_M)
        for i in range(-reach, reach + 1):
            for j in range(-reach, reach + 1):
                # The aircraft is somewhere in square (0, 0), so allow one extra square.
                if np.hypot(max(abs(i) - 1, 0), max(abs(j) - 1, 0)) * SQUARE_M < (
                    self._scenery_distance_m
                ):
                    tile = self._scenery.attachNewNode("square")
                    square.instanceTo(tile)
                    tile.setPos(i * SQUARE_M, j * SQUARE_M, 0)

    def update(self, position_ned_m: Vector3) -> None:
        north, east, down = position_ned_m
        self._ground.setPos(0, 0, down)
        for name, (size_m, turn_deg) in LAYERS.items():
            u, v = layer_offset(north, east, size_m, turn_deg)
            self._root.setShaderInput(f"offset_{name}", LVector4f(u, v, 0, 0))

        if -down > self._scenery_distance_m:
            self._scenery.hide()
        else:
            self._scenery.show()
            self._scenery.setPos(scenery_position(position_ned_m))


def scenery_position(position_ned_m: Vector3) -> LVector3f:
    """The squares move with the aircraft in whole steps, so each tree stays in its place."""
    north, east, down = position_ned_m
    return LVector3f(
        -split_into_cells(east, SQUARE_M)[1], -split_into_cells(north, SQUARE_M)[1], down
    )


def _ground_disc(sides: int = 96):
    """Rings that grow with distance: small triangles near the aircraft, huge ones far away."""
    radii = np.geomspace(30.0, GROUND_RADIUS_M, 26)
    angles = np.arange(sides) * 2 * pi / sides
    ring = np.stack([np.cos(angles), np.sin(angles), np.zeros(sides)], axis=-1)
    points = np.concatenate([[(0.0, 0.0, 0.0)], *(ring * r for r in radii)])
    i = np.arange(sides)
    j = (i + 1) % sides
    triangles = [np.stack([np.zeros(sides, int), 1 + i, 1 + j], axis=-1)]
    for r in range(len(radii) - 1):
        inner, outer = 1 + r * sides, 1 + (r + 1) * sides
        triangles.append(np.stack([inner + i, outer + i, outer + j], axis=-1))
        triangles.append(np.stack([inner + i, outer + j, inner + j], axis=-1))
    normals = np.tile((0.0, 0.0, 1.0), (len(points), 1))
    colours = np.ones((len(points), 4))
    return make_geom_node("ground", points, normals, colours, np.concatenate(triangles))


# --- one square of trees and houses ---


def _pointed_tree():
    """A five-sided cone, 1 m high: corners, normals, triangles."""
    angles = np.arange(5) * 2 * pi / 5
    base = np.stack([0.24 * np.cos(angles), 0.24 * np.sin(angles), np.full(5, 0.04)], axis=-1)
    points = np.concatenate([base, [(0, 0, 1)]])
    normals = np.concatenate([base * (3.8, 3.8, 0) + (0, 0, 0.2), [(0, 0, 1)]])
    triangles = [(i, (i + 1) % 5, 5) for i in range(5)]
    return points, normals, np.array(triangles)


def _round_tree():
    """A five-sided ball, 1 m high."""
    angles = np.arange(5) * 2 * pi / 5
    side = np.stack([np.cos(angles), np.sin(angles), np.zeros(5)], axis=-1)
    low, high = side * 0.36 + (0, 0, 0.28), side * 0.38 + (0, 0, 0.66)
    points = np.concatenate([low, high, [(0, 0, 1), (0, 0, 0)]])
    normals = np.concatenate([side + (0, 0, -0.4), side + (0, 0, 0.5), [(0, 0, 1), (0, 0, -1)]])
    triangles = []
    for i in range(5):
        j = (i + 1) % 5
        triangles += [(i, j, 5 + j), (i, 5 + j, 5 + i), (5 + i, 5 + j, 10), (j, i, 11)]
    return points, normals, np.array(triangles)


def _house():
    """Walls and a ridged roof, 1 m wide, separate corners for sharp edges."""
    a, b, wall, ridge = 0.5, 0.8, 0.45, 0.85
    faces = [  # corners in anticlockwise order seen from outside
        [(a, -b, 0), (a, b, 0), (a, b, wall), (a, -b, wall)],
        [(-a, b, 0), (-a, -b, 0), (-a, -b, wall), (-a, b, wall)],
        [(-a, -b, 0), (a, -b, 0), (a, -b, wall), (0, -b, ridge), (-a, -b, wall)],
        [(a, b, 0), (-a, b, 0), (-a, b, wall), (0, b, ridge), (a, b, wall)],
        [(a, -b, wall), (a, b, wall), (0, b, ridge), (0, -b, ridge)],
        [(-a, b, wall), (-a, -b, wall), (0, -b, ridge), (0, b, ridge)],
    ]
    points, normals, triangles, is_roof = [], [], [], []
    for number, face in enumerate(faces):
        corners = np.array(face, dtype=float)
        normal = np.cross(corners[1] - corners[0], corners[2] - corners[0])
        normal /= np.linalg.norm(normal)
        first = len(points)
        points += list(corners)
        normals += [normal] * len(face)
        is_roof += [number >= 4] * len(face)
        triangles += [(first, first + k, first + k + 1) for k in range(1, len(face) - 1)]
    return np.array(points), np.array(normals), np.array(triangles), np.array(is_roof)


def _scenery_square(tree_spacing_m: float):
    rng = np.random.default_rng(7)
    parts = []

    def place(shape, x, y, width, height, turn, colour, house):
        points, normals, triangles = shape
        c, s = np.cos(turn), np.sin(turn)
        spin = np.array([(c, s, 0), (-s, c, 0), (0, 0, 1)])
        moved = (points * (width, width, height)) @ spin + (x, y, 0)
        colours = np.broadcast_to(colour, (len(points), 3))
        colours = np.concatenate([colours, np.ones((len(points), 1))], axis=1)
        anchor = np.tile((x, y, 0.0, float(house)), (len(points), 1))
        parts.append((moved, normals @ spin, colours, triangles, anchor))

    count = int(SQUARE_M / tree_spacing_m)
    shapes = [_pointed_tree(), _round_tree()]
    for row in range(count):
        for column in range(count):
            x, y = (np.array([column, row]) + rng.uniform(0, 1, 2)) * SQUARE_M / count
            pointed = rng.random() < 0.55
            height = rng.uniform(11, 20) if pointed else rng.uniform(8, 13)
            green = np.array((0.16, 0.26, 0.13) if pointed else (0.25, 0.35, 0.14))
            colour = green * rng.uniform(0.8, 1.25)
            place(shapes[not pointed], x, y, height, height, rng.uniform(0, pi), colour, False)

    *house, is_roof = _house()
    for _ in range(140):
        x, y = rng.uniform(0, SQUARE_M, 2)
        walls = np.array((0.80, 0.77, 0.70)) * rng.uniform(0.85, 1.1)
        roof = np.array([(0.55, 0.27, 0.20), (0.40, 0.33, 0.30), (0.48, 0.24, 0.18)])[
            rng.integers(3)
        ]
        colour = np.where(is_roof[:, None], roof, walls)
        width = rng.uniform(8, 13)
        turn = rng.choice([0.3, 0.3 + pi / 2])
        place(house, x, y, width, rng.uniform(8, 11), turn, colour, True)

    firsts = np.cumsum([0] + [len(p[0]) for p in parts[:-1]])
    points, normals, colours, _, anchors = (np.concatenate([p[k] for p in parts]) for k in range(5))
    triangles = np.concatenate([p[3] + first for p, first in zip(parts, firsts, strict=True)])
    return make_geom_node("scenery", points, normals, colours, triangles, anchors)
