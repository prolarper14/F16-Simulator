"""Puts the sky, land, aircraft and cameras together."""

from math import degrees

from direct.showbase.ShowBase import ShowBase
from panda3d.core import AntialiasAttrib, LVector3f

from f22sim.contracts import ViewFrame, ViewSettings
from f22sim.render.aircraft import Aircraft
from f22sim.render.cameras import (
    CHASE_BEHIND_ABOVE_M,
    ChaseCamera,
    place_chase_camera,
    place_cockpit_camera,
)
from f22sim.render.cockpit import make_cockpit
from f22sim.render.f16_cockpit import AIRCRAFT_NAMES, F16Cockpit
from f22sim.render.f16_cockpit.layout import LOOK_AHEAD_DEG
from f22sim.render.f16_exterior import F16Exterior
from f22sim.render.land import GROUND_RADIUS_M, Land
from f22sim.render.quality import QUALITIES
from f22sim.render.shaders import SUN_DIRECTION, check_shaders
from f22sim.render.sky import Sky

# Nothing closer than this is drawn. Larger values sort distant objects better.
_NEAR_CHASE_M = 1.0
_NEAR_COCKPIT_M = 0.2
# The F-16 is shorter, so the camera is closer: it fills the view like the first jet did.
_F16_CHASE_BEHIND_ABOVE_M = (21.6, 5.0)


class WorldView:
    """The aircraft's centre of gravity is always at (0, 0, 0); the world moves past it."""

    def __init__(self, base: ShowBase, settings: ViewSettings, aircraft: str = "") -> None:
        quality = QUALITIES[settings.quality]
        self._base = base
        self._field_of_view_deg = degrees(settings.field_of_view_rad)
        self.root = base.render.attachNewNode("world")
        self.root.setAntialias(AntialiasAttrib.M_multisample)  # used if the window offers it
        self.root.setShaderInput("sun_direction", SUN_DIRECTION)
        self.root.setShaderInput("view_distance", settings.view_distance_m)

        self._sky = Sky(self.root, quality)
        self._land = Land(self.root, quality)
        is_f16 = aircraft in AIRCRAFT_NAMES
        self.aircraft = (F16Exterior if is_f16 else Aircraft)(self.root)
        self._chase_place = _F16_CHASE_BEHIND_ABOVE_M if is_f16 else CHASE_BEHIND_ABOVE_M
        self.f16 = F16Cockpit(self.aircraft.root) if is_f16 else None
        self._cockpit = self.f16.root if self.f16 else make_cockpit(self.aircraft.root)
        self._chase = ChaseCamera()
        self.in_cockpit = False
        self._use_camera()

        # Send everything to the graphics card now, not when it first comes into view.
        if base.win is not None and base.win.getGsg() is not None:
            check_shaders(self.root, base.win.getGsg())
            self.root.prepareScene(base.win.getGsg())

    def update(self, frame: ViewFrame) -> None:
        if "camera" in frame.keys.pressed:
            self.in_cockpit = not self.in_cockpit
            self._use_camera()

        state = frame.snapshot.state
        # Physics keeps the ground at altitude 0. Use the position itself, so that the
        # ground and the aircraft can never disagree.
        altitude_m = -state.position_ned_m[2]

        self.aircraft.update(state, altitude_m)
        chase_attitude = self._chase.update(frame.snapshot)  # keep it ready while in the cockpit
        camera = self._base.camera
        if self.in_cockpit:
            if self.f16:
                self.f16.update(frame)
                self.f16.head.update(frame.keys.held, frame.frame_dt_s)
                self.f16.place_camera(camera, state.attitude)
            else:
                place_cockpit_camera(camera, state.attitude)
        else:
            place_chase_camera(camera, chase_attitude, altitude_m, self._chase_place)

        position = camera.getPos(self._base.render)
        self.root.setShaderInput("camera_position", LVector3f(position))
        self.root.setShaderInput("camera_altitude", max(altitude_m + position.z, 0.0))
        self._land.update(state.position_ned_m)
        self._sky.update(state.position_ned_m, position)

    def _use_camera(self) -> None:
        self.aircraft.show_outside(not self.in_cockpit)
        if self.f16:
            self.f16.head.look_at(LOOK_AHEAD_DEG)
        if self.in_cockpit:
            self._cockpit.show()
        else:
            self._cockpit.hide()
        lens = self._base.camLens
        # Field of view is measured across the width; the height follows the window shape.
        lens.setFov(self._field_of_view_deg)
        near = _NEAR_COCKPIT_M if self.in_cockpit else _NEAR_CHASE_M
        lens.setNearFar(near, GROUND_RADIUS_M * 1.1)
