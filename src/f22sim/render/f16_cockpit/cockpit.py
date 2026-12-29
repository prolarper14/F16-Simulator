"""Puts the F-16A cockpit together and moves its instruments.

Every picture is drawn once, at the start. After that, each frame only turns, slides, shows
or hides ready-made parts, which costs almost nothing.
"""

from math import asin, cos, degrees, pi, sin

from panda3d.core import (
    LQuaternionf,
    LVector3f,
    NodePath,
    OmniBoundingVolume,
    PNMImage,
    SamplerState,
    Texture,
    TextureStage,
    TransparencyAttrib,
)

from f22sim.contracts import FlightWarning, Quaternion, ViewFrame
from f22sim.contracts.airspeed import calibrated_airspeed_knots
from f22sim.contracts.rotations import euler_from_quaternion
from f22sim.contracts.units import metres_to_feet
from f22sim.render.f16_cockpit import faces, gauges, layout, structure
from f22sim.render.f16_cockpit.head import Head
from f22sim.render.f16_cockpit.solids import FLAT, METRES_PER_INCH, Plane, Solid
from f22sim.render.f16_cockpit.steady import LastGood
from f22sim.render.frames import panda_quaternion
from f22sim.render.shaders import make_shader

AIRCRAFT_NAMES = ("f16", "f16_validation")

_VERTEX = """
in vec4 p3d_Vertex;
in vec3 p3d_Normal;
in vec4 p3d_Color;
in vec4 anchor;  // picture position, glow, light
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelMatrix;
uniform mat4 p3d_TextureMatrix[1];
out vec3 position;
out vec3 normal;
out vec4 paint;
out vec2 place;
out vec2 glow_light;
void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
    position = (p3d_ModelMatrix * p3d_Vertex).xyz;
    normal = mat3(p3d_ModelMatrix) * p3d_Normal;
    paint = p3d_Color;
    place = (p3d_TextureMatrix[0] * vec4(anchor.xy, 0.0, 1.0)).xy;
    glow_light = anchor.zw;
}
"""
_FRAGMENT = """
uniform sampler2D p3d_Texture0;
in vec3 position;
in vec3 normal;
in vec4 paint;
in vec2 place;
in vec2 glow_light;
out vec4 colour;
void main() {
    vec3 n = normalize(normal);
    vec3 to_eye = normalize(camera_position - position);
    vec3 surface = paint.rgb * texture(p3d_Texture0, place).rgb;
    vec3 lit = surface * mix(sunlight(n) * glow_light.y, vec3(1.0), glow_light.x);
    float highlight = pow(max(dot(n, normalize(to_eye + sun_direction)), 0.0), 30.0);
    colour = vec4(lit + paint.a * 0.5 * highlight * glow_light.y, 1.0);
}
"""
_GLASS_FRAGMENT = """
in vec3 position;
in vec3 normal;
in vec4 paint;
in vec2 place;
in vec2 glow_light;
out vec4 colour;
void main() { colour = vec4(paint.rgb, 0.05); }
"""

# How far the controls move. The real stick senses force and hardly moves (published); the
# amounts here are estimated.
_STICK_DEG = 2.5
_THROTTLE_INCHES = 3.6
_AFTERBURNER_INCHES = 1.1
_PEDAL_INCHES = 0.7
_CLOCK_START_S = 10 * 3600.0  # flights start at 10 o'clock
_INCH = METRES_PER_INCH


class NumberWheels:
    """The rolling digits of a counter."""

    def __init__(self, cockpit, plane: Plane, left, v, width, height, count, out=0.012) -> None:
        self.wheels = []
        for i in range(count):
            node = cockpit.textured("wheel", cockpit.wheel_texture)
            plane.place(node, left + i * width, v - height / 2, out)
            node.setScale(width / 0.62, 1, height)
            cockpit.wheel_card.copyTo(node)
            self.wheels.append(node)

    def show(self, value: float, step: float) -> None:
        positions = gauges.drum_positions(value, step, len(self.wheels))
        for wheel, position in zip(self.wheels, positions, strict=True):
            wheel.setTexOffset(TextureStage.getDefault(), 0, position / 10)


class F16Cockpit:
    def __init__(self, aircraft_root: NodePath) -> None:
        self.root = aircraft_root.attachNewNode("f16_cockpit")
        x, y, z = layout.EYE_M
        self.root.setPos(x, y + layout.HEAD_BACK_M, z)
        self.root.setShader(make_shader(_VERTEX, _FRAGMENT))
        self.root.setTexture(_white())
        self.head = Head()
        self._fuel_flow = gauges.FuelFlow()
        self._last_good = LastGood()

        self.root.attachNewNode(structure.fixed_parts().node("fixed"))
        self._add_panels()
        self._add_flight_instruments()
        self._add_engine_instruments()
        self._add_lamps()
        self._add_controls()
        self._add_glass()
        # It is all around the camera, so always draw all of it. With land 400 km away in the
        # same picture, Panda3D's own test of what is in view is not exact enough so close by:
        # parts at the edge of the picture went missing now and then.
        self.root.node().setBounds(OmniBoundingVolume())
        self.root.node().setFinal(True)

    # --- building ---

    def textured(self, name: str, texture: Texture) -> NodePath:
        node = self.root.attachNewNode(name)
        node.setTexture(texture)
        return node

    def _show(self, plane: Plane, canvas, name: str, pieces=(None,), out=0.0, light=1.0) -> None:
        solid = Solid()
        for outline in pieces:
            solid.card(plane, canvas, out, outline, light)
        self.textured(name, canvas.texture(name)).attachNewNode(solid.node(name))

    def _add_panels(self) -> None:
        main = (
            [(-10.4, -10.4), (-4.0, -10.4), (-4.0, 0.0), (-7.75, 0.0), (-10.4, -3.35)],
            [(-4.0, -10.75), (3.9, -10.75), (3.9, 0.0), (-4.0, 0.0)],
            [(3.9, -10.2), (12.05, -10.2), (12.05, -8.4), (11.7, -5.0), (10.5, -3.2), (7.55, 0.0),
             (3.9, 0.0)],
            [(-13.4, -10.6), (-11.27, -10.6), (-11.27, -3.4), (-13.0, -3.4)],
        )  # fmt: skip

        def under_the_shield(_u, v):
            return 0.72 + 0.28 * min(-v / 5.0, 1.0)

        self._show(
            layout.MAIN_PANEL, faces.main_panel(), "main_panel", main, light=under_the_shield
        )
        self._show(layout.HUD_FACE, faces.hud_panel(), "hud_panel")
        self._pedestal_canvas = faces.pedestal()
        self._show(layout.PEDESTAL, self._pedestal_canvas, "pedestal")
        self._show(layout.SCOPE, faces.radar_scope(), "radar_scope", out=0.40)
        self._show(layout.LEFT_AUXILIARY, faces.left_auxiliary(), "left_auxiliary", light=0.9)
        self._show(layout.RIGHT_AUXILIARY, faces.right_auxiliary(), "right_auxiliary", light=0.9)
        self._show(layout.LEFT_CONSOLE, faces.console(faces.LEFT_CONSOLE), "left_console")
        self._show(layout.RIGHT_CONSOLE, faces.console(faces.RIGHT_CONSOLE), "right_console")

    def _part(self, name: str, solid: Solid, plane: Plane, u, v, out=0.05) -> NodePath:
        node = self.root.attachNewNode(name)
        plane.place(node, u, v, out)
        node.attachNewNode(solid.node(name))
        return node

    def _ball(self, name: str, radius: float, u, v, texture) -> tuple[NodePath, NodePath]:
        """A magnified attitude ball, seen through a round window. Returns (bank, card) nodes.

        Only its front is made. Pitch slides the picture over it, and bank turns it.
        """
        solid = Solid()
        curve = 0.75  # how strongly the picture is squeezed towards the edge, as on a ball
        across = asin(curve)

        def corner(ring, turn):
            x, y = (ring / 6 * f(2 * pi * turn / 36) for f in (sin, cos))
            place = [faces.BALL_SEEN_DEG * asin(curve * a) / across for a in (x, y)]
            uv = (place[0] / (2 * faces.BALL_SIDE_DEG) + 0.5,
                  place[1] / (2 * faces.BALL_TOP_DEG) + 0.5)  # fmt: skip
            height = 0.02 + 0.13 * (1 - (ring / 6) ** 2)
            return FLAT.at(x * radius, y * radius, height), uv, 1.0 - 0.45 * (ring / 6) ** 4

        for ring in range(6):
            for turn in range(36):
                corners = [corner(ring, turn), corner(ring + 1, turn), corner(ring + 1, turn + 1),
                           corner(ring, turn + 1)]  # fmt: skip
                points, uv, light = zip(*corners, strict=True)
                if ring == 0:  # the middle is a point: use triangles
                    points, uv, light = points[:3], uv[:3], light[:3]
                solid.face(points, (1, 1, 1), (0, 1, 0), 0.0, glow=0.35, uv=uv, light=light)
        bank = self.root.attachNewNode(name)
        layout.MAIN_PANEL.place(bank, u, v, 0.02)
        bank = bank.attachNewNode("bank")
        card = bank.attachNewNode(solid.node("ball"))
        card.setTexture(texture)
        return bank, card

    def _add_flight_instruments(self) -> None:
        main, pedestal = layout.MAIN_PANEL, layout.PEDESTAL
        wheel = faces.number_wheel()
        self.wheel_texture = wheel.texture("number_wheel")
        card = Solid()
        card.card(FLAT, wheel, box=(0, 0, 0.62, 1))
        self.wheel_card = NodePath(card.node("digit"))

        # Airspeed: the pointer carries a dark mask. Its gap shows the Mach disc behind it.
        disc = Solid()
        picture = faces.mach_disc()
        disc.card(FLAT, picture, outline=faces.half_disc(faces.MACH_DISC_RADIUS, 0, 360, 40)[:-1])
        self._mach = self._part("mach", disc, main, *faces.AIRSPEED, 0.02)
        self._mach.setTexture(picture.texture("mach"))
        needle = _airspeed_pointer()
        self._airspeed = self._part("airspeed", needle, main, *faces.AIRSPEED, 0.05)
        picture = faces.mach_mask()
        plate = self._airspeed.attachNewNode(_mach_plate(picture).node("mach_plate"))
        plate.setTexture(picture.texture("mach_plate"))
        limit = self._part("speed_limit", _limit_pointer(), main, *faces.AIRSPEED, 0.045)
        limit.setR(gauges.AIRSPEED_KNOTS.angle_deg(800))  # its place on a photograph

        ball = faces.attitude_ball().texture("attitude_ball")
        self._bank, self._pitch = self._ball("attitude", 1.10, *faces.ATTITUDE, ball)
        self._standby_bank, self._standby_pitch = self._ball("standby", 0.82, *faces.STANDBY, ball)
        fixed = Solid()
        for (u, v), size in ((faces.ATTITUDE, 1.0), (faces.STANDBY, 0.75)):
            _miniature_aircraft(fixed, main, u, v, size)
        self.root.attachNewNode(fixed.node("miniature_aircraft"))
        self._bank_marks = [
            self._part("bank_pointer", _bank_pointer(radius), main, *place, 0.19)
            for place, radius in ((faces.ATTITUDE, 1.13), (faces.STANDBY, 0.85))
        ]

        needle, ball = Solid(), Solid()
        needle.box(FLAT, 0, 0, 0.13, 0.08, 0.0, 0.02, faces.WHITE)
        ball.post(FLAT, 0, 0, [(0, 0.062), (0.02, 0.05)], (0.02, 0.02, 0.02), 12)
        u, v = faces.ATTITUDE
        self._turn_needle, self._slip_ball = (
            self._part(name, solid, main, u, v + down, 0.03).getChild(0)
            for name, solid, down in (("turn_needle", needle, -1.53), ("slip_ball", ball, -1.63))
        )

        # On the real altimeter the pointer passes behind the windows with numbers.
        self._altimeter = self._part(
            "altimeter", structure.pointer(1.36, 0.13), pedestal, *faces.ALTIMETER, 0.02
        )
        u, v = faces.ALTIMETER
        windows = [
            [(u + left, v + low), (u + right, v + low), (u + right, v + high), (u + left, v + high)]
            for left, low, right, high in faces.ALTIMETER_WINDOWS
        ]
        self._show(pedestal, self._pedestal_canvas, "altimeter_windows", windows, out=0.03)
        self._altitude_wheels = NumberWheels(
            self, pedestal, u - 0.93, v + 0.03, 0.31, 0.42, 3, out=0.042
        )
        striped = faces.number_wheel(hatched_zero=True).texture("first_wheel")
        self._altitude_wheels.wheels[0].setTexture(striped, 1)

        rose = Solid()
        picture = faces.compass_card()
        rose.card(FLAT, picture, outline=faces.half_disc(1.29, 0, 360, 48)[:-1])
        u, v = faces.HEADING
        self._compass = self._part("compass", rose, pedestal, u, v - 0.12, 0.02)
        self._compass.setTexture(picture.texture("compass"))
        self._course = self._part("course", _course_arrow(), pedestal, u, v - 0.12, 0.04)
        fixed = Solid()
        _aircraft_symbol(fixed, pedestal, u, v - 0.12)
        self.root.attachNewNode(fixed.node("lubber"))

        self._climb = self._part("climb", structure.pointer(0.92, 0.11), main, *faces.CLIMB)

        tape = Solid()
        picture = faces.alpha_tape()
        tape.card(FLAT, picture, box=(-0.55, -1.16, 0.55, 1.16))
        self._alpha = self._part("alpha", tape, main, faces.ALPHA[0], faces.ALPHA[1] + 0.05, 0.015)
        self._alpha.setTexture(picture.texture("alpha_tape"))
        index = Solid()
        for side in (-1, 1):
            u, v = faces.ALPHA[0], faces.ALPHA[1] + 0.05
            tip = [(u + side * 0.55, v + 0.09), (u + side * 0.55, v - 0.09), (u + side * 0.36, v)]
            index.face([main.at(*p, 0.04) for p in tip], faces.WHITE, main.at(u, v, -1))
        line = [
            (u - 0.4, v - 0.012),
            (u + 0.4, v - 0.012),
            (u + 0.4, v + 0.012),
            (u - 0.4, v + 0.012),
        ]
        index.face([main.at(*p, 0.035) for p in line], faces.WHITE, main.at(u, v, -1))
        self.root.attachNewNode(index.node("alpha_index"))

        strip = Solid()
        picture = faces.standby_compass()
        strip.card(FLAT, picture, box=(0, -0.3, 1.5, 0.3))
        self._magnetic = self._part("magnetic", strip, layout.RIGHT_AUXILIARY, -2.35, -1.45, 0.02)
        texture = picture.texture("magnetic")
        texture.setWrapU(SamplerState.WM_repeat)
        self._magnetic.setTexture(texture)
        aux = layout.RIGHT_AUXILIARY
        clock = faces.CLOCK
        self._hours = self._part("hours", structure.pointer(0.48, 0.09), aux, *clock, 0.03)
        self._minutes = self._part("minutes", structure.pointer(0.78, 0.07), aux, *clock, 0.045)
        self._seconds = self._part("seconds", structure.pointer(0.85, 0.03), aux, *clock, 0.06)
        self._cabin = self._part("cabin", structure.pointer(0.55, 0.07), aux, *faces.CABIN, 0.03)

    def _add_engine_instruments(self) -> None:
        main = layout.MAIN_PANEL

        def needle(name, place, length, out=0.05, colour=faces.WHITE, hub=0.0):
            shape = structure.pointer(length, 0.12 * max(length, 0.6), colour, hub)
            return self._part(name, shape, main, *place, out)

        self._rpm = needle("rpm", faces.RPM, 0.84)
        self._ftit = needle("ftit", faces.FTIT, 0.84)
        self._nozzle = needle("nozzle", faces.NOZZLE, 0.62)
        self._oil = needle("oil", faces.OIL, 0.43)
        self._flow = needle("fuel_flow", faces.FUEL_FLOW, 0.84)
        # Two pointers: front and right tanks, back and left tanks.
        self._fuel_front = needle("fuel_front", faces.FUEL, 0.95, 0.05, hub=0.1)
        self._fuel_back = needle("fuel_back", faces.FUEL, 0.80, 0.07, (0.72, 0.72, 0.68), 0.1)
        u, v = faces.FUEL
        self._fuel_wheels = NumberWheels(self, main, u - 0.79, v - 0.62, 0.21, 0.26, 3)
        u, v = faces.FUEL_FLOW
        self._flow_wheels = NumberWheels(self, main, u - 0.47, v + 0.42, 0.21, 0.28, 3)

    def _lamp(self, name, plane, u, v, words, size, colour, ink) -> NodePath:
        """The lit picture of a lamp. It is hidden while the lamp is off."""
        picture = faces.lamp_label(words, *size, colour, ink)
        solid = Solid()
        solid.card(FLAT, picture, glow=1.0)
        node = self._part(name, solid, plane, u, v, 0.03)
        node.setTexture(picture.texture(name))
        node.hide()
        return node

    def _add_lamps(self) -> None:
        dark, amber, red = (0.03, 0.03, 0.03), (0.98, 0.62, 0.08), (0.95, 0.12, 0.07)
        unlit = Solid()
        left, right = structure.EYEBROW_LEFT, structure.EYEBROW_RIGHT
        size = (1.25, 0.80)
        pictures = (
            (left, 0.66, ("MASTER", "CAUTION"), (0.10, 0.065, 0.02)),
            (left, -0.66, (" ",), (0.10, 0.065, 0.02)),
            (right, -0.66, ("ENG FIRE", "HYD-OIL"), (0.075, 0.018, 0.018)),
            (right, 0.66, ("CANOPY", "TO-LDG"), (0.075, 0.018, 0.018)),
        )
        for plane, u, words, colour in pictures:
            picture = faces.lamp_label(words, *size, colour, (0.30, 0.28, 0.24))
            card = Solid()
            card.card(FLAT, picture)
            node = self._part("lamp_off", card, plane, u, 0, 0.0)
            node.setTexture(picture.texture("lamp_off"))
        self.master_caution = self._lamp(
            "master_caution", left, 0.66, 0, ("MASTER", "CAUTION"), size, amber, dark
        )
        self.fuel_low = []
        for row, column in ((2, 1), (3, 1)):
            u = faces.CAUTION_ORIGIN[0] + column * faces.CAUTION_STEP[0]
            v = faces.CAUTION_ORIGIN[1] - row * faces.CAUTION_STEP[1]
            words = tuple(faces.CAUTIONS[row][column].rsplit(" ", 1))
            self.fuel_low.append(
                self._lamp(
                    "fuel_low", layout.RIGHT_AUXILIARY, u, v, words, (1.05, 0.46), amber, dark
                )
            )

        # Angle-of-attack lights: red slow arrow, green circle, yellow fast arrow.
        plane = structure.LAMPS_LEFT
        colours = {"slow": red, "on speed": (0.15, 0.95, 0.30), "fast": (0.98, 0.80, 0.10)}
        self.approach_lights = {}
        for i, (name, colour) in enumerate(colours.items()):
            v = 0.58 - i * 0.58
            _approach_symbol(unlit, plane, 0, v, name, tuple(0.10 * c + 0.03 for c in colour), 0.0)
            lit = Solid()
            _approach_symbol(lit, FLAT, 0, 0, name, colour, 1.0)
            node = self._part("approach_light", lit, plane, 0, v, 0.02)
            node.hide()
            self.approach_lights[name] = node
        # The speed brake window: the word CLOSED, or nine dots when open.
        closed, opened = Solid(), Solid()
        picture = faces.lamp_label(("CLOSED",), 0.98, 0.34, faces.BLACK, faces.WHITE)
        closed.card(FLAT, picture)
        for i in range(9):
            opened.post(FLAT, -0.3 + 0.3 * (i % 3), 0.22 - 0.22 * (i // 3), [(0, 0.07), (0.01,
                        0.07)],
                        faces.WHITE, 8)  # fmt: skip
        self._brake_shut = self._part("brake", closed, layout.LEFT_AUXILIARY, -2.2, -8.6, 0.02)
        self._brake_shut.setTexture(picture.texture("closed"))
        self._brake_open = self._part("brake", opened, layout.LEFT_AUXILIARY, -2.2, -8.6, 0.02)
        self.root.attachNewNode(unlit.node("unlit"))

    def _add_controls(self) -> None:
        self.stick = self.root.attachNewNode("stick")
        self.stick.setPos(*(c * _INCH for c in layout.STICK.at(0, 0)))
        self.stick.attachNewNode(structure.side_stick().node("stick"))
        self.throttle = self.root.attachNewNode("throttle")
        self._throttle_start = tuple(c * _INCH for c in layout.THROTTLE.at(0, 0))
        self.throttle.setPos(*self._throttle_start)
        self.throttle.attachNewNode(structure.throttle_grip().node("throttle"))
        self.pedals = []
        for side in (-1, 1):
            pedal = self.root.attachNewNode("pedal")
            pedal.setPos(side * 5.6 * _INCH, 36 * _INCH, -28 * _INCH)
            pedal.attachNewNode(structure.rudder_pedal().node("pedal"))
            self.pedals.append(pedal)

    def _add_glass(self) -> None:
        """Almost invisible: `ui` draws the HUD symbols here."""
        solid = Solid()
        corners = [
            (x / _INCH, (y - layout.HEAD_BACK_M) / _INCH, z / _INCH)
            for x, y, z in layout.HUD_GLASS_CORNERS_M
        ]
        solid.face(corners, (0.35, 0.60, 0.50), (0, 40, 0))
        self.glass = self.root.attachNewNode("hud_glass")
        self.glass.attachNewNode(solid.node("hud_glass"))
        self.glass.setShader(make_shader(_VERTEX, _GLASS_FRAGMENT))
        self.glass.setTransparency(TransparencyAttrib.M_alpha)
        self.glass.setDepthWrite(False)

        # Turn off this cockpit's shader and pictures for whatever is attached here.
        self.hud_root = self.root.attachNewNode("hud_root")
        self.hud_root.setPos(0, -layout.HEAD_BACK_M, 0)
        self.hud_root.setShaderOff()
        self.hud_root.setTextureOff()

    def attach_hud(self, node: NodePath) -> NodePath:
        """Put HUD symbols in the cockpit: they are seen exactly when the cockpit is.

        The node's origin becomes the pilot's eye, with x right, y forward, z up, in metres.
        See "HUD" in F16_COCKPIT.md.
        """
        node.reparentTo(self.hud_root)
        return node

    # --- every frame ---

    def update(self, frame: ViewFrame) -> None:
        snapshot, command = self._last_good.clean(frame.snapshot, frame.command)
        state = snapshot.state
        roll, pitch, heading = map(degrees, euler_from_quaternion(state.attitude))
        heading %= 360.0

        knots = calibrated_airspeed_knots(snapshot.dynamic_pressure_pa, snapshot.mach)
        angle = gauges.AIRSPEED_KNOTS.angle_deg(knots)
        self._airspeed.setR(angle)
        self._mach.setR(angle - gauges.MACH.angle_deg(snapshot.mach))
        # The ball shows the horizon: it turns against the bank, and its picture slides
        # down as the nose goes up.
        for bank, ball in ((self._bank, self._pitch), (self._standby_bank, self._standby_pitch)):
            bank.setR(-roll)
            ball.setTexOffset(TextureStage.getDefault(), 0, pitch / (2 * faces.BALL_TOP_DEG))
        for mark in self._bank_marks:
            mark.setR(-roll)
        self._turn_needle.setX(gauges.turn_needle_inches(state.rates_body_radps[2]) * _INCH)
        self._slip_ball.setX(gauges.slip_ball_inches(snapshot.accelerometer_body_g) * _INCH)
        feet = metres_to_feet(snapshot.altitude_m)
        shown = gauges.altimeter_feet(feet)
        self._altimeter.setR(shown % 1000.0 * 0.36)
        self._altitude_wheels.show(shown, 100.0)
        self._compass.setR(-heading)
        self._course.setR(-heading)
        self._magnetic.setTexOffset(
            TextureStage.getDefault(), (360.0 - heading) / 360.0 - 0.75 / 9.0, 0
        )
        climb = metres_to_feet(snapshot.climb_rate_mps) * 60.0 / 1000.0
        self._climb.setR(gauges.CLIMB_1000_FPM.angle_deg(climb))
        alpha = degrees(snapshot.alpha_rad)
        shown = max(-27.0, min(27.0, alpha))
        self._alpha.setTexOffset(TextureStage.getDefault(), 0, shown / (2 * faces.ALPHA_TAPE_DEG))
        light = gauges.approach_light(alpha)
        for name, node in self.approach_lights.items():
            _switch(node, name == light)
        clock = _CLOCK_START_S + snapshot.time_s
        self._hours.setR(clock / 120.0 % 360.0)
        self._minutes.setR(clock / 10.0 % 360.0)
        self._seconds.setR(clock * 6.0 % 360.0)
        # The cabin follows the outside up to 8000 feet, then holds (estimated).
        self._cabin.setR(min(max(feet, 0.0), 8000.0) / 50000.0 * 330.0)

        self._update_engine(snapshot)

        warnings = snapshot.warnings
        _switch(self.master_caution, bool(warnings))
        for lamp in self.fuel_low:
            _switch(lamp, FlightWarning.LOW_FUEL in warnings)
        braking = state.controls.speedbrake_rad > 0.02
        _switch(self._brake_open, braking)
        _switch(self._brake_shut, not braking)

        # Pulling back is nose up. A positive P leans the top backwards; a positive R, right.
        self.stick.setHpr(0, command.pitch * _STICK_DEG, command.roll * _STICK_DEG)
        x, y, z = self._throttle_start
        travel = command.throttle * _THROTTLE_INCHES
        if command.afterburner and command.throttle > 0.99:
            travel += _AFTERBURNER_INCHES
        self.throttle.setY(y + travel * _INCH)
        for side, pedal in zip((-1, 1), self.pedals, strict=True):
            pedal.setY((36 + side * command.yaw * _PEDAL_INCHES) * _INCH)

    def _update_engine(self, snapshot) -> None:
        power = max(snapshot.state.engine_power)
        self._rpm.setR(gauges.RPM_PERCENT.angle_deg(gauges.rpm_percent(power)))
        self._ftit.setR(gauges.FTIT_100C.angle_deg(gauges.ftit_100c(power)))
        self._nozzle.setR(gauges.NOZZLE_PERCENT.angle_deg(gauges.nozzle_percent(power)))
        self._oil.setR(gauges.OIL_PSI.angle_deg(gauges.oil_psi(power)))
        pph = self._fuel_flow.update(snapshot)
        self._flow.setR(gauges.FUEL_FLOW_1000_PPH.angle_deg(pph / 1000.0))
        self._flow_wheels.show(pph, 100.0)
        pounds = snapshot.state.fuel_kg * gauges.LB_PER_KG
        # The simulator has one amount of fuel. Assume it is shared equally.
        angle = gauges.FUEL_100_LB.angle_deg(pounds / 2 / 100.0)
        self._fuel_front.setR(angle)
        self._fuel_back.setR(angle)
        self._fuel_wheels.show(pounds, 100.0)

    def place_camera(self, camera, attitude: Quaternion) -> None:
        """Put the camera at the pilot's eye, looking where the head points."""
        aircraft = panda_quaternion(attitude)
        right, up = self.head.look_deg
        eye = [e + m for e, m in zip(layout.EYE_M, self.head.lean_m, strict=True)]
        head = LQuaternionf()
        head.setHpr((-right, up, 0.0))
        camera.setPos(aircraft.xform(LVector3f(*eye)))
        camera.setQuat(head * aircraft)


def _switch(node: NodePath, on: bool) -> None:
    if on == node.isHidden():
        if on:
            node.show()
        else:
            node.hide()


def _white() -> Texture:
    image = PNMImage(1, 1)
    image.fill(1.0)
    texture = Texture("white")
    texture.load(image)
    return texture


# --- small shapes ---


def _airspeed_pointer() -> Solid:
    """As on the real dial, the pointer is two white pieces: the Mach number shows between."""
    s = structure.pointer(0.42, 0.12, tail=0.14)
    tip = [(-0.06, 1.14), (-0.02, 0.98), (0.02, 0.98), (0.06, 1.14), (0.06, 1.26), (0, 1.38),
           (-0.06, 1.26)]  # fmt: skip
    s.face([FLAT.at(*p) for p in tip], faces.WHITE, (0, 1, 0))
    return s


def _mach_plate(picture) -> Solid:
    """The dark plate behind the pointer, with a gap where the Mach number shows."""
    s = Solid()
    gap, radius = faces.MACH_WINDOW_DEG, faces.MACH_DISC_RADIUS + 0.01
    for size, start, end, steps in ((radius, gap, 360 - gap, 40), (0.52, -gap, gap, 8)):
        edge = faces.half_disc(size, start, end, steps)
        for a, b in zip(edge, edge[1:], strict=False):
            s.card(FLAT, picture, -0.01, [(0, 0), a, b])
    return s


def _limit_pointer() -> Solid:
    """The red and white striped pointer that marks the highest speed allowed."""
    s = Solid()
    for i in range(8):
        low, high = 0.62 + i * 0.055, 0.62 + (i + 1) * 0.055
        bar = [(-0.045, low), (0.045, low + 0.04), (0.045, high + 0.04), (-0.045, high)]
        s.face([FLAT.at(*p) for p in bar], faces.RED if i % 2 == 0 else (0.55, 0.52, 0.5),
               (0, 1, 0))  # fmt: skip
    return s


_BALL_FRONT = 0.17  # the squashed balls bulge this far, in inches, so markers sit above


def _miniature_aircraft(s: Solid, plane: Plane, u, v, size) -> None:
    """The fixed yellow aircraft symbol in front of an attitude ball."""
    yellow = (0.92, 0.70, 0.08)
    for side in (-1, 1):
        wing = [(0.95, 0.03), (0.95, -0.03), (0.38, -0.03), (0.38, 0.03)]
        dip = [(0.38, 0.03), (0.38, -0.03), (0.18, -0.20), (0.18, -0.13)]
        rise = [(0.18, -0.13), (0.18, -0.20), (0.0, -0.05), (0.0, 0.02)]
        for shape in (wing, dip, rise):
            points = [plane.at(u + side * a * size, v + b * size, _BALL_FRONT) for a, b in shape]
            s.face(points, yellow, plane.at(u, v, -1), glow=0.3)


def _bank_pointer(radius: float) -> Solid:
    """A small triangle at the bottom, pointing outwards at the bank marks."""
    s = Solid()
    shape = [(0, -radius), (0.09, -radius + 0.17), (-0.09, -radius + 0.17)]
    s.face([FLAT.at(*p) for p in shape], faces.WHITE, (0, 1, 0))
    return s


def _course_arrow() -> Solid:
    """Course arrow and deviation bar. Without a navigation station it stays on north."""
    s = Solid()
    behind = (0, 1, 0)
    for low, high in ((0.45, 0.72), (-0.85, -0.45), (-0.40, 0.40)):
        bar = [(-0.025, low), (0.025, low), (0.025, high), (-0.025, high)]
        s.face([FLAT.at(*p) for p in bar], faces.WHITE, behind)
    s.face([FLAT.at(*p) for p in ((-0.09, 0.70), (0.09, 0.70), (0, 0.86))], faces.WHITE, behind)
    for x in (-0.5, -0.25, 0.25, 0.5):
        s.post(FLAT, x, 0, [(0, 0.03), (0.01, 0.03)], faces.WHITE, 8)
    return s


def _aircraft_symbol(s: Solid, plane: Plane, u, v) -> None:
    """The fixed aircraft in the middle of the compass, and the mark for the heading."""
    behind = plane.at(u, v, -1)
    for w, h, y in ((0.05, 0.42, 0.0), (0.40, 0.05, 0.04), (0.18, 0.05, -0.17)):
        corners = [(-w / 2, y - h / 2), (w / 2, y - h / 2), (w / 2, y + h / 2), (-w / 2, y + h / 2)]
        s.face([plane.at(u + a, v + b, 0.07) for a, b in corners], faces.WHITE, behind)
    mark = [(-0.03, 1.16), (0.03, 1.16), (0.03, 1.42), (-0.03, 1.42)]
    s.face([plane.at(u + a, v + b, 0.06) for a, b in mark], faces.WHITE, behind)


def _approach_symbol(s: Solid, plane: Plane, u, v, name: str, colour, glow: float) -> None:
    """Strokes of the lights beside the HUD: a V, a ring, or a V upside down."""
    behind = plane.at(u, v, -1)
    if name == "on speed":
        outer = faces.half_disc(0.20, 0, 360, 20)
        inner = faces.half_disc(0.12, 0, 360, 20)
        for i in range(20):
            ring = (outer[i], outer[i + 1], inner[i + 1], inner[i])
            s.face([plane.at(u + a, v + b, 0.01) for a, b in ring], colour, behind, glow=glow)
        return
    way = 1 if name == "slow" else -1
    for side in (-1, 1):
        arm = [(0, -0.19), (0, -0.05), (side * 0.27, 0.19), (side * 0.27, 0.05)]
        s.face([plane.at(u + a, v + way * b, 0.01) for a, b in arm], colour, behind, glow=glow)
