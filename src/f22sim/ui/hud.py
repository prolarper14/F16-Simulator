"""Draws the HUD on the cockpit's glass. F16_HUD.md explains every symbol."""

from dataclasses import replace
from math import isfinite

import numpy as np
from panda3d.core import (
    AntialiasAttrib,
    Geom,
    GeomEnums,
    GeomLines,
    GeomNode,
    GeomVertexArrayFormat,
    GeomVertexData,
    GeomVertexFormat,
    LMatrix4f,
    LVecBase3f,
    LVecBase4f,
    NodePath,
    Shader,
    TransparencyAttrib,
)

from f22sim.contracts import AircraftState, HudGlass, SimSnapshot
from f22sim.contracts.airspeed import calibrated_airspeed_knots
from f22sim.contracts.rotations import euler_from_quaternion, normalise
from f22sim.contracts.units import degrees, metres_to_feet
from f22sim.ui import symbols
from f22sim.ui.projection import GlassEdges, LadderAim, flight_path_marker
from f22sim.ui.symbols import Readings

# Tuned: bright enough to read against the sky, with a thin dark edge for white clouds.
_GREEN = (0.25, 1.0, 0.40, 1.0)
_EDGE = (0.0, 0.10, 0.03, 0.55)
_LINE_PIXELS, _EDGE_PIXELS = 1.5, 3.5  # in a window 720 pixels high
_BIN = 10  # among the last things drawn

# Only the ladder can reach past the glass: the rest always fits on it. This shader cuts its lines
# off at the edges and around the other numbers. A ladder number is never cut, because "15"
# without its 1 is a wrong reading: if any part of it would be lost, all of it is left out.
_LADDER_VERTEX = """#version 130
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 to_hud;
uniform vec3 glass_edges[4];
uniform vec4 no_numbers[COUNT];
in vec4 p3d_Vertex;
in vec4 number;  // the middle of the number this belongs to, and its size; 0 for a line
out vec3 direction;

bool number_fits() {
    vec3 middle = (to_hud * vec4(number.xyz, 1.0)).xyz;
    if (middle.y <= 0.0) return false;
    vec2 place = middle.xz / middle.y;
    float size = number.w * (1.0 + dot(place, place));  // things look larger away from ahead
    for (int i = 0; i < 4; i++)
        if (dot(glass_edges[i].xy, place) + size > glass_edges[i].z) return false;
    for (int i = 0; i < COUNT; i++)
        if (distance(place, clamp(place, no_numbers[i].xy, no_numbers[i].zw)) < size) return false;
    return true;
}

void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    if (number.w > 0.0 && !number_fits()) gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // out of sight
    direction = (to_hud * p3d_Vertex).xyz;
}
""".replace("COUNT", str(len(symbols.NO_LADDER_NUMBERS)))
_LADDER_FRAGMENT = """#version 130
uniform vec4 p3d_Color;
uniform vec3 glass_edges[4];
uniform vec4 kept_free[COUNT];
in vec3 direction;
out vec4 colour;
void main() {
    if (direction.y <= 0.0) discard;
    vec2 place = direction.xz / direction.y;
    for (int i = 0; i < 4; i++)
        if (dot(glass_edges[i].xy, place) > glass_edges[i].z) discard;
    for (int i = 0; i < COUNT; i++)
        if (all(greaterThan(place, kept_free[i].xy)) && all(lessThan(place, kept_free[i].zw)))
            discard;
    colour = p3d_Color;
}
""".replace("COUNT", str(len(symbols.KEPT_FREE)))

_SNAPSHOT_NUMBERS = ("time_s", "mach", "dynamic_pressure_pa", "load_factor_g", "altitude_m")


class GoodValues:
    """Replaces every number that is broken (NaN or infinite) by the last good one."""

    def __init__(self) -> None:
        self._forget()

    def _forget(self) -> None:
        self._good = {name: 0.0 for name in _SNAPSHOT_NUMBERS}
        self._good |= {"velocity": (0.0, 0.0, 0.0), "attitude": (1.0, 0.0, 0.0, 0.0)}

    def _keep(self, name: str, value):
        values = value if isinstance(value, tuple) else (value,)
        good = all(map(isfinite, values)) and (name != "attitude" or any(values))
        if good:
            self._good[name] = value
        return self._good[name]

    def clean(self, snapshot: SimSnapshot) -> SimSnapshot:
        if snapshot.time_s < self._good["time_s"]:  # a new flight: the old values mean nothing
            self._forget()
        numbers = {name: self._keep(name, getattr(snapshot, name)) for name in _SNAPSHOT_NUMBERS}
        state: AircraftState = replace(
            snapshot.state,
            velocity_body_mps=self._keep("velocity", snapshot.state.velocity_body_mps),
            attitude=normalise(self._keep("attitude", snapshot.state.attitude)),
        )
        return replace(snapshot, state=state, **numbers)


class MostG:
    """The highest g since the flight began."""

    def __init__(self) -> None:
        self._time_s = float("inf")
        self.value = 0.0

    def update(self, snapshot: SimSnapshot) -> float:
        if snapshot.time_s < self._time_s:  # the first frame, or the flight was restarted
            self.value = snapshot.load_factor_g
        self._time_s = snapshot.time_s
        self.value = max(self.value, snapshot.load_factor_g)
        return self.value


def _lines(name: str, points: np.ndarray, usage=GeomEnums.UH_static, form=None) -> Geom:
    """Separate lines; each pair of points is one."""
    data = GeomVertexData(name, form or GeomVertexFormat.getV3(), usage)
    data.uncleanSetNumRows(len(points))
    memoryview(data.modifyArray(0)).cast("B")[:] = points.astype(np.float32).tobytes()
    lines = GeomLines(usage)
    lines.addNextVertices(len(points))
    geom = Geom(data)
    geom.addPrimitive(lines)
    return geom


def _ladder_format() -> GeomVertexFormat:
    """A place, and the number it belongs to: see symbols.ladder."""
    columns = GeomVertexArrayFormat()
    columns.addColumn("vertex", 3, GeomEnums.NT_float32, GeomEnums.C_point)
    columns.addColumn("number", 4, GeomEnums.NT_float32, GeomEnums.C_other)
    return GeomVertexFormat.registerFormat(GeomVertexFormat(columns))


class Hud:
    """`node` belongs at the pilot's eye: x right, y forward along the nose, z up, in metres."""

    def __init__(self, glass: HudGlass) -> None:
        self.node = NodePath("hud")
        self._edges = GlassEdges(glass)
        self._aim = LadderAim()
        self._good = GoodValues()
        self._most_g = MostG()
        self._shown: Readings | None = None

        self.symbols = NodePath("symbols")
        self._panel = GeomNode("panel")
        self.symbols.attachNewNode(self._panel)
        self.ladder = self._add(
            "ladder", self.symbols, np.hstack(symbols.ladder()), _ladder_format()
        )
        self.marker = self.symbols.attachNewNode("flight_path_marker")
        self._free = self._add("free", self.marker, symbols.flight_path_symbol(False))
        self._held = self._add("held", self.marker, symbols.flight_path_symbol(True))

        shader = Shader.make(Shader.SL_GLSL, _LADDER_VERTEX, _LADDER_FRAGMENT)
        self.ladder.setShader(shader, 2)
        for name, areas in (
            ("kept_free", symbols.KEPT_FREE),
            ("no_numbers", symbols.NO_LADDER_NUMBERS),
        ):
            places = np.tan(np.radians(areas))
            self.ladder.setShaderInput(name, [LVecBase4f(*map(float, p)) for p in places])
        self.ladder.setShaderInput("glass_edges", [LVecBase3f(*e) for e in self._edges.edges])
        self.node.setShaderOff(1)
        self.node.setTextureOff(1)
        self.node.setLightOff(1)
        self.node.setFogOff(1)
        self.node.setDepthTest(False)
        self.node.setDepthWrite(False)
        self.node.setTransparency(TransparencyAttrib.M_alpha)
        self.node.setAntialias(AntialiasAttrib.M_line, 1)
        # Everything is drawn twice: first a wide dark line, then a thin green one on top.
        self._layers = []
        for order, (name, colour, pixels) in enumerate(
            (("edge", _EDGE, _EDGE_PIXELS), ("light", _GREEN, _LINE_PIXELS))
        ):
            layer = self.node.attachNewNode(name)
            layer.setColor(colour, 1)
            layer.setBin("fixed", _BIN + order)
            self.symbols.instanceTo(layer)
            self._layers.append((layer, pixels))
        self.set_window_height(720)

    @staticmethod
    def _add(name: str, parent: NodePath, points: np.ndarray, form=None) -> NodePath:
        node = GeomNode(name)
        node.addGeom(_lines(name, points, form=form))
        return parent.attachNewNode(node)

    def set_window_height(self, pixels: int) -> None:
        """Lines are measured in pixels: make them thicker on a finer screen."""
        for layer, width in self._layers:
            layer.setRenderModeThickness(width * max(pixels / 720.0, 0.7))

    def update(self, snapshot: SimSnapshot) -> None:
        snapshot = self._good.clean(snapshot)
        attitude = snapshot.state.attitude
        most_g = self._most_g.update(snapshot)

        marker = flight_path_marker(self._edges, snapshot.state.velocity_body_mps)
        x, z = marker.place if marker else (0.0, 0.0)  # at rest the ladder follows the nose
        self.marker.setPos(x * symbols.FAR_M, symbols.FAR_M, z * symbols.FAR_M)
        _switch(self._free, marker is not None and not marker.limited)
        _switch(self._held, marker is not None and marker.limited)

        right, ahead, up = self._aim.axes(attitude, (x, z))
        turn = LMatrix4f(*right, 0, *ahead, 0, *up, 0, 0, 0, 0, 1)
        self.ladder.setMat(turn)
        self.ladder.setShaderInput("to_hud", turn)

        readings = Readings(
            knots=calibrated_airspeed_knots(
                max(snapshot.dynamic_pressure_pa, 0.0), max(snapshot.mach, 0.0)
            ),
            feet=metres_to_feet(snapshot.altitude_m),
            heading_deg=degrees(euler_from_quaternion(attitude)[2]) % 360.0,
            g=snapshot.load_factor_g,
            most_g=most_g,
            mach=snapshot.mach,
        )
        if readings != self._shown:
            self._shown = readings
            self._panel.removeAllGeoms()
            points = symbols.on_glass(symbols.panel(readings))
            self._panel.addGeom(_lines("panel", points, GeomEnums.UH_stream))


def _switch(node: NodePath, on: bool) -> None:
    if on == node.isHidden():
        if on:
            node.show()
        else:
            node.hide()
