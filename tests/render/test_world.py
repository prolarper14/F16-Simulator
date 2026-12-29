"""Draws the real world into an invisible picture and looks at the pixels.

Opening a window and building the world is slow, so most tests share one.
"""

from dataclasses import fields
from math import radians

import numpy as np
import pytest
from panda3d.core import LVector3f

from f22sim.contracts import ViewSettings
from f22sim.contracts.rotations import body_to_world
from f22sim.render import aircraft, create_world_view, land
from f22sim.render.frames import panda_from_flight
from f22sim.render.quality import QUALITIES
from f22sim.render.shaders import SUN_DIRECTION
from f22sim.render.textures import field_pixels, noise_pixels

WIDTH, HEIGHT = 320, 180


def settings(quality="low", field_of_view=90.0, view_distance=40000.0):
    return ViewSettings(quality, radians(field_of_view), view_distance)


@pytest.fixture(scope="module")
def shared_view(base):
    view = create_world_view(base, settings(), "f22_inspired")
    yield view
    view.root.removeNode()


@pytest.fixture
def view(shared_view, make_frame):
    """The shared world, always starting in the chase view with everything visible."""
    shared_view.update(make_frame(press=["camera"] if shared_view.in_cockpit else []))
    yield shared_view
    shared_view.aircraft.root.show()


def picture(base):
    base.graphicsEngine.renderFrame()
    texture = base.win.getScreenshot()
    pixels = np.frombuffer(texture.getRamImageAs("RGB"), np.uint8)
    return pixels.reshape(HEIGHT, WIDTH, 3).astype(float)  # the bottom row is first


def difference(a, b):
    """The average change of a pixel, out of 255."""
    return abs(a - b).mean()


# --- the aircraft and cameras ---


@pytest.mark.parametrize("cockpit", [False, True])
def test_the_aircraft_turns_to_its_attitude(base, view, make_frame, cockpit):
    frame = make_frame(roll=40, pitch=25, heading=110, press=["camera"] if cockpit else [])
    view.update(frame)
    seen = base.render.getRelativeVector(view.aircraft.root.find("shape"), (0.6, 0.8, 0.1))
    # The same direction in body axes: forward 0.8, right 0.6, down -0.1.
    expected = body_to_world(frame.snapshot.state.attitude, (0.8, 0.6, -0.1))
    assert tuple(seen) == pytest.approx(panda_from_flight(expected), abs=1e-5)


def test_the_chase_camera_keeps_its_distance_from_the_first_jet(base, view, make_frame):
    view.update(make_frame())
    assert tuple(base.camera.getPos()) == pytest.approx((0, -27.0, 6.2), abs=1e-4)


def test_the_chase_camera_lags_behind_a_roll(base, view, make_frame):
    for i in range(30):
        view.update(make_frame(roll=2 * i, time_s=100 + i / 60))
    camera_right = view.aircraft.root.getRelativeVector(base.camera, (1, 0, 0))
    # Still rolled less than the aircraft, so its right side points above the right wing.
    assert 0.2 < camera_right.z < 0.9


def test_the_camera_key_switches_views(base, view, make_frame):
    cockpit = view.aircraft.root.find("**/cockpit")
    covers = [view.aircraft.root.find(f"**/{n}") for n in ("canopy", "cockpit_section")]
    for press, inside in ([], False), (["camera"], True), ([], True), (["camera"], False):
        view.update(make_frame(press=press, paused=True))
        assert view.in_cockpit == inside
        assert (base.camera.getPos().length() < 10) == inside
        assert cockpit.isHidden() != inside
        assert [part.isHidden() for part in covers] == [inside, inside]


def test_the_cockpit_is_drawn_but_leaves_the_middle_clear(base, view, make_frame):
    view.update(make_frame(press=["camera"]))
    cockpit = picture(base)
    view.aircraft.root.hide()
    empty = picture(base)
    middle, bottom = np.s_[90:130, 120:200], np.s_[:20, 100:220]
    assert difference(cockpit[middle], empty[middle]) == 0
    assert difference(cockpit[bottom], empty[bottom]) > 40
    assert cockpit[bottom].mean() < 60  # dark dashboard


def test_the_cockpit_turns_with_the_aircraft(base, view, make_frame):
    view.update(make_frame(press=["camera"], heading=90, pitch=20))
    ahead = base.render.getRelativeVector(base.camera, (0, 1, 0))
    assert tuple(ahead) == pytest.approx((0.9396926, 0, 0.3420201), abs=1e-5)


# --- shadow ---


def test_the_shadow_lies_where_the_sunbeam_meets_the_ground(base, view, make_frame):
    view.update(make_frame(position=(0.0, 0.0, -200.0), roll=30, heading=70))
    shadow = base.render.getRelativePoint(view.root.find("shadow"), (0, 0, 0))
    assert shadow.z == pytest.approx(-200.0)
    towards_sun = -shadow / shadow.length()  # from the shadow, through the aircraft
    assert (towards_sun - SUN_DIRECTION).length() < 1e-5


@pytest.mark.parametrize("height", [0.5, 5.0, 50.0])
def test_a_low_flight_prints_nothing(base, view, make_frame, capfd, height):
    view.update(make_frame(position=(0.0, 0.0, -height), roll=20))
    picture(base)
    printed = capfd.readouterr()
    assert printed.out + printed.err == ""


# --- the land ---


def test_ground_is_below_and_sky_above(base, view, make_frame):
    view.update(make_frame(position=(5000.0, 0.0, -3000.0)))
    view.aircraft.root.hide()
    pixels = picture(base)
    sky, ground = pixels[-20:], pixels[:20]
    assert sky[..., 2].mean() > sky[..., 0].mean() + 40  # clearly blue
    assert ground.std(axis=(0, 1)).mean() > 3 * sky[-5:].std(axis=(0, 1)).mean()  # has detail


@pytest.mark.parametrize("start", [(4000.0, 2500.0), (100_000.0, -100_000.0)])
def test_the_ground_moves_past_at_the_right_speed(base, view, make_frame, start):
    """Look straight down from 1600 m. The view is 3200 m wide, so a pixel is 10 m."""
    view.aircraft.root.hide()
    pictures = []
    for north, east in (0.0, 0.0), (200.0, 100.0):
        position = (start[0] + north, start[1] + east, -1600.0)
        view.update(make_frame(position=position, pitch=-90, press=[]))
        base.camera.setPosHpr(0, 0, 0, 0, -90, 0)  # exactly at the aircraft; north is up
        view.root.setShaderInput("camera_position", LVector3f(0, 0, 0))
        view.root.setShaderInput("camera_altitude", 1600.0)
        pictures.append(picture(base))
    before, after = pictures
    # 200 m north is 20 pixels up, and 100 m east is 10 pixels right.
    same_place = difference(before[20:, 10:], after[:-20, :-10])
    assert same_place < 0.15 * difference(before, after)


def test_ground_and_trees_are_at_altitude_zero(base, view, make_frame):
    view.update(make_frame(position=(700.0, 300.0, -120.0), roll=50))
    squares = view.root.findAllMatches("land/scenery/square")
    assert len(squares) > 4
    for node in [view.root.find("land/ground"), *squares]:
        assert base.render.getRelativePoint(node, (0, 0, 0)).z == pytest.approx(-120.0)
    # Trees stand up from there: the tallest is about 20 m.
    low, high = view.root.find("land/scenery").getTightBounds()
    assert -120.1 < low.z < -119.0
    assert -108.0 < high.z < -98.0


def test_trees_and_houses_are_drawn(base, view, make_frame):
    view.update(make_frame(position=(4000.0, 2500.0, -100.0)))
    view.aircraft.root.hide()
    with_trees = picture(base)
    scenery = view.root.find("land/scenery")
    scenery.hide()
    without = picture(base)
    scenery.show()
    assert difference(with_trees[:90], without[:90]) > 0.5


def test_nothing_shakes_100_km_away(base, view, make_frame):
    """Move 1 mm at a time. The picture must stay almost the same, not jump about."""
    pictures = []
    for i in range(6):
        view.update(make_frame(position=(100_000.0 + i / 1000, -100_000.0, -60.0), time_s=i / 60))
        pictures.append(picture(base))
    for a, b in zip(pictures, pictures[1:], strict=False):
        assert difference(a, b) < 0.05


def test_the_same_place_always_looks_the_same(base, view, make_frame):
    view.update(make_frame(position=(70_000.0, 30_000.0, -200.0)))
    first = picture(base)
    view.update(make_frame(position=(-20_000.0, 5_000.0, -200.0), time_s=1.0))
    assert difference(picture(base), first) > 5
    view.update(make_frame(position=(70_000.0, 30_000.0, -200.0)))
    assert difference(picture(base), first) < 0.01


def test_flying_adds_nothing_to_the_scene(view, make_frame):
    """New land costs no building work, so it cannot cause a pause."""
    count = len(view.root.findAllMatches("**"))
    for i in range(50):
        view.update(make_frame(position=(i * 2500.0, i * -1700.0, -100.0), time_s=i))
    assert len(view.root.findAllMatches("**")) == count


def test_haze_is_thinner_high_up(base, view, make_frame):
    """The same view of the ground, told that the air is that of 1 km and of 10 km."""
    view.update(make_frame(position=(5000.0, 0.0, -1000.0)))
    view.aircraft.root.hide()
    told = view.root.getShaderInput("camera_altitude").getVector().x
    assert told == pytest.approx(1000.0 + base.camera.getZ(base.render), abs=0.01)
    low = picture(base)[65:80]  # ground some kilometres away
    view.root.setShaderInput("camera_altitude", 10_000.0)
    high = picture(base)[65:80]
    view.root.setShaderInput("view_distance", 1e9)
    no_haze = picture(base)[65:80]
    view.root.setShaderInput("view_distance", settings().view_distance_m)
    assert difference(low, no_haze) > 25
    assert difference(high, no_haze) < 3


# --- settings and failures ---


def test_settings_reach_the_picture(base, view, make_frame):
    frame = make_frame(position=(5000.0, 0.0, -1000.0))
    view.update(frame)
    clear = picture(base)[40:80]
    view.root.hide()
    hazy_view = create_world_view(
        base, settings(field_of_view=95.0, view_distance=5000.0), "f22_inspired"
    )
    hazy_view.update(frame)
    hazy = picture(base)[40:80]
    assert base.camLens.getHfov() == pytest.approx(95.0)
    hazy_view.root.removeNode()
    view.root.show()
    base.camLens.setFov(90)
    assert hazy.mean() > clear.mean() + 40  # haze is pale


def test_quality_setting_changes_the_scene(base, view, monkeypatch):
    texture_sizes = []

    def tiny_picture(size, seed):  # the real ones take seconds to make
        texture_sizes.append(size)
        return np.zeros((8, 8, 4))

    monkeypatch.setattr(land, "field_pixels", tiny_picture)
    corners = []
    for quality in ("low", "medium", "high"):
        other = create_world_view(base, settings(quality), "f22_inspired")
        nodes = other.root.findAllMatches("**/+GeomNode")
        corners.append(sum(n.node().getGeom(0).getVertexData().getNumRows() for n in nodes))
        other.root.removeNode()
    assert corners[0] < corners[1] < corners[2]
    assert texture_sizes[0] < texture_sizes[1] <= texture_sizes[2]


def test_a_broken_shader_stops_the_program(base, view, monkeypatch):
    monkeypatch.setattr(land, "field_pixels", lambda size, seed: np.zeros((8, 8, 4)))
    monkeypatch.setattr(aircraft, "LIT_FRAGMENT", "void main() { this is not a shader; }")
    with pytest.raises(RuntimeError, match="could not compile the shader for 'shape'"):
        create_world_view(base, settings(), "f22_inspired")
    base.render.findAllMatches("world")[-1].removeNode()


def test_ground_pictures_are_repeatable_and_join_up():
    for pixels in (field_pixels(256, seed=22), noise_pixels(256, 1.7, seed=5)):
        across_the_join = abs(pixels[:, 0] - pixels[:, -1]).mean()
        inside = abs(np.diff(pixels, axis=1)).mean()
        assert across_the_join < 3 * inside
    assert (field_pixels(256, seed=22) == field_pixels(256, seed=22)).all()


def test_every_quality_name_in_the_contract_works():
    quality = next(f for f in fields(ViewSettings) if f.name == "quality")
    assert set(quality.metadata["choices"]) == set(QUALITIES)
