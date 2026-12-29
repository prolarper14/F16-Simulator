"""Where directions appear on the HUD. Plain maths, without graphics.

HUD axes: x right, y forward along the nose, z up. A place on the HUD is written as a pair
(x / y, z / y): the tangents of the angles to the right of and above the nose.
"""

from dataclasses import dataclass
from math import hypot, radians, tan

from f22sim.contracts import HudGlass, Quaternion, Vector3
from f22sim.contracts.rotations import body_to_world, world_to_body

type Place = tuple[float, float]

_EDGE_MARGIN = tan(radians(0.9))  # keeps the whole flight path marker on the glass
_SLOWEST_MPS = 5.0  # estimated: slower than this, a direction of motion means nothing
_NEARLY_VERTICAL = 0.02  # about 1 degree from straight up or down


def hud_from_body(v: Vector3) -> Vector3:
    """(forward, right, down) to (right, forward, up)."""
    return (v[1], v[0], -v[2])


@dataclass(frozen=True, slots=True)
class Marker:
    place: Place
    limited: bool  # True: the real direction is outside the glass


class GlassEdges:
    def __init__(self, glass: HudGlass) -> None:
        self.corners = (glass.lower_left, glass.lower_right, glass.upper_right, glass.upper_left)
        places = [(x / y, z / y) for x, y, z in self.corners]
        self.middle: Place = tuple(sum(p[i] for p in places) / 4 for i in (0, 1))
        # Each edge as (a, b, c): a * x + b * z <= c is inside, measured as a distance.
        self.edges = []
        for (x1, z1), (x2, z2) in zip(places, places[1:] + places[:1], strict=True):
            length = hypot(x2 - x1, z2 - z1)
            a, b = (z2 - z1) / length, (x1 - x2) / length  # corners run anticlockwise
            self.edges.append((a, b, a * x1 + b * z1))

    def inside_by(self, place: Place) -> float:
        """Distance to the nearest edge; negative outside."""
        return min(c - a * place[0] - b * place[1] for a, b, c in self.edges)

    def hold_inside(self, direction: Vector3) -> Marker:
        """The place for a direction, held at the edge on the way from the middle to it."""
        x, y, z = direction
        mx, mz = self.middle
        if y > 1e-6:
            place = (x / y, z / y)
            if self.inside_by(place) >= _EDGE_MARGIN:
                return Marker(place, False)
            dx, dz = place[0] - mx, place[1] - mz
        else:
            dx, dz = x, z  # sideways or backwards: just point the right way
            if hypot(dx, dz) < 1e-9:
                dz = -1.0  # straight backwards: any edge is as good
        # The first edge met on the way out.
        part = min(
            (c - _EDGE_MARGIN - a * mx - b * mz) / (a * dx + b * dz)
            for a, b, c in self.edges
            if a * dx + b * dz > 1e-12
        )
        return Marker((mx + part * dx, mz + part * dz), True)


def flight_path_marker(edges: GlassEdges, velocity_body_mps: Vector3) -> Marker | None:
    """None if the aircraft hardly moves."""
    if hypot(*velocity_body_mps) < _SLOWEST_MPS:
        return None
    return edges.hold_inside(hud_from_body(velocity_body_mps))


class LadderAim:
    """Turns the pitch ladder: level with the horizon, and centred on the flight path marker."""

    def __init__(self) -> None:
        self._ahead_world: Vector3 = (1.0, 0.0, 0.0)

    def axes(self, attitude: Quaternion, centre: Place) -> tuple[Vector3, Vector3, Vector3]:
        """The ladder's right, ahead and up directions, in HUD axes.

        "Ahead" is level, in the compass direction in which `centre` is seen.
        """
        n, e, _ = body_to_world(attitude, (1.0, centre[0], -centre[1]))
        level = hypot(n, e)
        # Straight up or down there is no compass direction, so keep the last one.
        if level > _NEARLY_VERTICAL:
            self._ahead_world = (n / level, e / level, 0.0)
        n, e, _ = self._ahead_world
        world = ((-e, n, 0.0), (n, e, 0.0), (0.0, 0.0, -1.0))
        return tuple(hud_from_body(world_to_body(attitude, v)) for v in world)
