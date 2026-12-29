from math import atan2, degrees, inf, nan, pi, radians, tan

import numpy as np
import pytest
from panda3d.core import LVector3f, NodePath
from tests.render.test_aircraft import corners

from f22sim.contracts import ControlOutputs, ViewSettings
from f22sim.render import create_world_view
from f22sim.render import f16_exterior as f16
from f22sim.render.aircraft import Aircraft
from f22sim.render.f16_exterior import F16Exterior, nozzle_opening
from f22sim.render.shaders import SUN_DIRECTION
from f22sim.render.skin import SkinBuilder, gentle_interpolation, smooth_curve

FOOT_M = 0.3048


@pytest.fixture(scope="module")
def shared_aircraft():
    return F16Exterior(NodePath("world"))


@pytest.fixture
def aircraft(shared_aircraft, make_frame):
    shared_aircraft.update(make_frame().snapshot.state, 500.0)
    return shared_aircraft


def triangles(aircraft, names=None):
    """All solid triangles in model axes, as (count, 3 corners, 3). Hidden parts are left out."""
    everything = []
    for node in aircraft.root.findAllMatches("**/+GeomNode"):
        name = node.getName()
        if name in ("plate", "flame") or node.isHidden() or (names and name not in names):
            continue
        points, _ = corners(node)
        matrix = np.array(node.getMat(aircraft.root)).reshape(4, 4)
        points = points @ matrix[:3, :3] + matrix[3, :3]
        index = node.node().getGeom(0).getPrimitive(0).getVertices().getHandle().getData()
        everything.append(points[np.frombuffer(index, np.uint32).reshape(-1, 3)])
    return np.concatenate(everything)


def first_hits(faces, starts, directions):
    """For each ray: how far away the first triangle is, and whether we see its front."""
    a, ab, ac = faces[:, 0], faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]
    starts, directions = np.broadcast_arrays(np.atleast_2d(starts), np.atleast_2d(directions))
    distances, fronts = [], []
    for start, direction in zip(starts, directions, strict=True):
        across = np.cross(direction, ac)
        facing = np.einsum("ij,ij->i", ab, across)  # positive: we see the front
        facing = np.where(abs(facing) < 1e-12, np.nan, facing)
        from_a = start - a
        turned = np.cross(from_a, ab)
        u = np.einsum("ij,ij->i", from_a, across) / facing
        v = turned @ direction / facing
        far = np.einsum("ij,ij->i", ac, turned) / facing
        far = np.where((u >= 0) & (v >= 0) & (u + v <= 1) & (far > 0), far, np.inf)
        nearest = far.argmin()
        distances.append(far[nearest])
        # The body and its lining share one place, but only one of them faces us.
        fronts.append(bool((facing[far < far[nearest] + 0.001] > 0).any()))
    return np.array(distances), np.array(fronts)


def solid_points(aircraft):
    """Every corner of the neutral aircraft in model axes, without glow and flame."""
    everything = []
    for node in aircraft.root.findAllMatches("**/+GeomNode"):
        if node.getName() not in ("plate", "flame"):
            points, _ = corners(node)
            matrix = np.array(node.getMat(aircraft.root)).reshape(4, 4)
            everything.append(points @ matrix[:3, :3] + matrix[3, :3])
    return np.vstack(everything)


# --- size and place ---


def test_overall_size_matches_the_published_dimensions(aircraft):
    points = solid_points(aircraft)
    size = points.max(axis=0) - points.min(axis=0)
    assert size[0] == pytest.approx(9.45, abs=0.01)  # NASA TP-1538, over the launchers
    assert size[1] == pytest.approx(15.09, abs=0.01)  # NASA TP-1538, with the nose probe
    # The published height, 5.01 m, includes the landing gear, which comes later. The
    # drawings put the ground about 0.6 m below the ventral fins.
    assert 5.01 - 0.75 < size[2] < 5.01 - 0.4


def test_the_wing_has_the_published_area_sweep_and_mean_chord():
    wing = f16._wing(1)
    front, back = (np.array([wing.point(out, b) for out in (0, 1)]) for b in (0.0, 1.0))
    sweep = atan2(front[1, 1] - front[0, 1], front[1, 0] - front[0, 0])
    assert degrees(sweep) == pytest.approx(40.0, abs=0.01)
    assert back[0, 1] == pytest.approx(back[1, 1])  # straight back edge
    tip = back[1, 1] - front[1, 1]
    root = back[0, 1] - (front[0, 1] - front[0, 0] * tan(sweep))  # on the centre line
    span = 2 * front[1, 0]
    area_ft2 = span * (root + tip) / 2 / 144
    taper = tip / root
    mean_chord_ft = 2 / 3 * root * (1 + taper + taper**2) / (1 + taper) / 12
    assert span / 12 == pytest.approx(30.0)
    assert area_ft2 == pytest.approx(300.0, abs=0.5)
    assert mean_chord_ft == pytest.approx(11.32, abs=0.01)


def test_the_centre_of_gravity_is_at_35_percent_of_the_mean_chord():
    """Find the mean chord on the finished wing, by adding up thin strips."""
    wing = f16._wing(1)
    root_bl = wing.point(0, 0)[0]
    out = np.linspace(-root_bl / (180 - root_bl), 1, 2001)  # from the centre line
    front = np.array([wing.point(o, 0)[1] for o in out])
    chord = np.array([wing.point(o, 1)[1] for o in out]) - front
    mean_chord = (chord**2).sum() / chord.sum()
    mean_front = (front * chord).sum() / chord.sum()
    assert f16.CG_S == pytest.approx(mean_front + 0.35 * mean_chord, abs=0.2)
    assert f16.at(0, f16.CG_S, f16.CG_WL) == (0, 0, 0)


def test_the_pilots_eye_is_under_the_canopy_and_sees_over_nose_and_side():
    s = np.array([153.0])
    x, y, z = f16.PILOT_EYE
    assert (x, y) == (0.0, pytest.approx((f16.CG_S - 153.0) * 0.0254))
    glass = f16._to_model(f16._canopy_grid(s))[0]
    assert 0.15 < glass[:, 2].max() - z < 0.35  # room for a helmet
    corner = f16._to_model(f16._canopy_grid(np.array([96.0])))[0]
    over_nose = atan2(z - corner[:, 2].min(), corner[0, 1] - y)
    assert degrees(over_nose) == pytest.approx(15.0, abs=1.0)
    over_side = atan2(z - glass[0, 2], glass[0, 0])
    assert degrees(over_side) == pytest.approx(43.0, abs=4.0)


def test_the_small_tail_and_the_fin_have_the_drawn_size(aircraft):
    """Read from the drawings, so these only guard against accidental changes."""
    tail = triangles(aircraft, ["tail_right"])
    assert tail[..., 0].max() == pytest.approx(2.72, abs=0.03)
    assert np.ptp(tail[..., 1]) == pytest.approx(79.5 * 0.0254, abs=0.03)
    # The fin's tip is at water line 220, above the rounded housing on its back edge.
    beside = [f16.at(100, 550, height) for height in (219, 221)]
    distances, _ = first_hits(triangles(aircraft), beside, (-1, 0, 0))
    assert np.isfinite(distances).tolist() == [True, False]


# --- moving parts ---


def shift(aircraft, make_frame, part, corner, **controls):
    """How the rearmost or foremost corner of a part moves (right, forward, up)."""
    node = aircraft.surfaces[part]
    points, _ = corners(node)
    pick = points[:, 1].argmin() if corner == "back" else points[:, 1].argmax()

    def where(frame):
        aircraft.update(frame.snapshot.state, 500.0)
        return np.array(aircraft.root.getRelativePoint(node, tuple(points[pick])))

    neutral = where(make_frame())
    return where(make_frame(controls=ControlOutputs(**controls))) - neutral


def test_pitching_up_raises_the_back_of_both_tails(aircraft, make_frame):
    left, right = (
        shift(aircraft, make_frame, f"tail_{side}", "back", tail_symmetric_rad=0.2)
        for side in ("left", "right")
    )
    assert left[2] > 0.1
    assert left[2] == pytest.approx(right[2], abs=1e-4)
    assert left[0] == pytest.approx(-right[0], abs=1e-4)


def test_the_tail_turns_about_a_point_within_its_root(aircraft, make_frame):
    front = shift(aircraft, make_frame, "tail_right", "front", tail_symmetric_rad=0.2)
    back = shift(aircraft, make_frame, "tail_right", "back", tail_symmetric_rad=0.2)
    assert front[2] < -0.1 < 0.1 < back[2]


@pytest.mark.parametrize("wrong", [nan, inf, -inf])
def test_wrong_numbers_leave_the_parts_where_they_were(aircraft, make_frame, wrong):
    names = ("tail_symmetric_rad", "rudder_rad", "flaperon_rad", "leading_edge_flap_rad",
             "speedbrake_rad")  # fmt: skip
    aircraft.update(
        make_frame(controls=ControlOutputs(**dict.fromkeys(names, 0.2)), power=1.6).snapshot.state,
        500.0,
    )
    before = {name: tuple(node.getQuat()) for name, node in aircraft.surfaces.items()}
    radius = aircraft.nozzle_radius_m
    bad = make_frame(controls=ControlOutputs(**dict.fromkeys(names, wrong)), power=wrong)
    aircraft.update(bad.snapshot.state, 500.0)
    after = {name: tuple(node.getQuat()) for name, node in aircraft.surfaces.items()}
    if wrong < 0:  # a speed brake cannot be less than closed
        before = {k: v for k, v in before.items() if "brake" not in k}
    assert {name: after[name] for name in before} == before
    assert aircraft.nozzle_radius_m == radius


@pytest.mark.parametrize(
    ("control", "part"), [("tail_differential_rad", "tail"), ("aileron_rad", "flaperon")]
)
def test_rolling_right_lowers_left_and_raises_right_back_edges(aircraft, make_frame, control, part):
    assert shift(aircraft, make_frame, f"{part}_left", "back", **{control: 0.2})[2] < -0.05
    assert shift(aircraft, make_frame, f"{part}_right", "back", **{control: 0.2})[2] > 0.05


def test_flaperons_go_down_together_and_add_to_the_roll(aircraft, make_frame):
    for part in ("flaperon_left", "flaperon_right"):
        assert shift(aircraft, make_frame, part, "back", flaperon_rad=0.2)[2] < -0.05
    both = {"flaperon_rad": 0.2, "aileron_rad": 0.2}
    assert shift(aircraft, make_frame, "flaperon_right", "back", **both)[2] == pytest.approx(0)
    assert shift(aircraft, make_frame, "flaperon_left", "back", **both)[2] < -0.1


def test_leading_edge_flaps_droop(aircraft, make_frame):
    for part in ("leading_edge_flap_left", "leading_edge_flap_right"):
        assert shift(aircraft, make_frame, part, "front", leading_edge_flap_rad=0.4)[2] < -0.1


def test_yawing_right_moves_the_rudder_to_the_right(aircraft, make_frame):
    assert shift(aircraft, make_frame, "rudder", "back", rudder_rad=0.2)[0] > 0.05


def test_speed_brakes_open_upwards_and_downwards(aircraft, make_frame):
    for side in ("left", "right"):
        for part, sign in (("upper", 1), ("lower", -1)):
            name = f"speedbrake_{part}_{side}"
            moved = shift(aircraft, make_frame, name, "back", speedbrake_rad=radians(60))
            assert sign * moved[2] > 0.5


@pytest.mark.parametrize("turn", [0.0, 0.35])
def test_nothing_shows_through_the_hinges(aircraft, make_frame, turn):
    """Look straight at wing and fin along lines that cross every hinge."""
    controls = ControlOutputs(leading_edge_flap_rad=turn, flaperon_rad=turn, rudder_rad=turn)
    aircraft.update(make_frame(controls=controls).snapshot.state, 500.0)
    aircraft.root.setQuat((1, 0, 0, 0))
    down, left = np.array([0, 0, -1.0]), np.array([-1.0, 0, 0])
    faces = triangles(aircraft)
    wing = faces[faces[..., 0].max(axis=1) > 1.2]  # leave out most of the body: faster
    fin = faces[faces[..., 2].max(axis=1) > 1.1]
    for foil, faces, direction, height, outs in (
        (f16._wing(1), wing, down, 2, np.linspace(0.15, 0.95, 9)),
        (f16._FIN, fin, left, 0, np.linspace(0.05, 0.92, 7)),
    ):
        side = 1 if foil.point(0.5, 0.5, 1)[height] > foil.point(0.5, 0.5)[height] else -1
        # Turned flaps end further forward, so stay away from the edges then.
        backs = np.linspace(0.02, 0.98, 121) if turn == 0 else np.linspace(0.12, 0.9, 81)
        points = [foil.point(o, b, side) for o in outs for b in backs]
        points = f16._to_model(np.array(points))
        distances, fronts = first_hits(faces, points - 5 * direction, direction)
        assert fronts.all()
        assert abs(distances - 5).max() < (0.006 if turn == 0 else 0.5)


def test_the_nozzle_closes_with_dry_power_and_opens_with_the_afterburner(aircraft, make_frame):
    assert nozzle_opening(0.0) > nozzle_opening(0.6) > nozzle_opening(1.0) == 0.0
    assert nozzle_opening(1.5) > 0.4
    assert nozzle_opening(2.0) == 1.0
    radius = []
    for power in (1.0, 2.0):
        aircraft.update(make_frame(power=power).snapshot.state, 500.0)
        radius.append(aircraft.nozzle_radius_m)
        assert aircraft.flame.isHidden() == (power == 1.0)
    assert radius[1] > 1.3 * radius[0]


def test_a_stronger_afterburner_has_a_longer_flame(aircraft, make_frame):
    lengths = []
    for power in (1.2, 1.6, 2.0):
        aircraft.update(make_frame(power=power).snapshot.state, 500.0)
        lengths.append(aircraft.flame.getSy())
    assert lengths[0] < 0.75 * lengths[2]
    assert lengths[0] < lengths[1] < lengths[2]


# --- shape ---


def directions_all_around(count):
    """Evenly spread unit vectors."""
    z = 1 - (2 * np.arange(count) + 1) / count
    turn = np.arange(count) * pi * (3 - 5**0.5)
    flat = np.sqrt(1 - z * z)
    return np.column_stack([flat * np.cos(turn), flat * np.sin(turn), z])


def test_from_outside_only_outer_faces_are_visible(aircraft):
    """A face seen from behind is not drawn, so you would look into the hollow aircraft."""
    faces = triangles(aircraft)
    targets = np.array([(x, y, 0) for x in (0, 0.4, -0.9) for y in np.linspace(-6, 7.5, 28)])
    for away in directions_all_around(14):
        distances, fronts = first_hits(faces, targets + 20 * away, -away)
        assert fronts[np.isfinite(distances)].all()


def test_the_pilot_never_sees_the_inside_of_the_aircraft(aircraft):
    aircraft.show_outside(False)
    faces = triangles(aircraft)
    aircraft.show_outside(True)
    ways = directions_all_around(500)
    distances, fronts = first_hits(faces, f16.PILOT_EYE, ways)
    assert fronts[np.isfinite(distances)].all()
    assert (distances[ways[:, 2] < -0.75] < 3).all()  # closed below him
    assert np.isinf(distances[ways[:, 2] > 0.6]).all()  # open above him

    def sees(right, forward, up):
        way = np.array([right, forward, up]) - f16.PILOT_EYE
        return first_hits(faces, f16.PILOT_EYE, way / np.linalg.norm(way))[0][0] < 20

    assert sees(0, 6.5, 0.38)  # the nose
    assert sees(0, -5.5, 2.5)  # the fin
    assert sees(3.0, -1.5, 0)  # the right wing
    assert sees(-3.0, -1.5, 0)


def test_the_wing_strips_share_their_corners(aircraft):
    """Two sheets with different corners along one line let the background through as dots."""
    line = 54.0  # where the leading-edge flap starts
    hinges = f16._flap_hinge(line), f16._flaperon_hinge(line)
    back, front = (f16.at(line, s, 0)[1] for s in reversed(hinges))
    points = triangles(aircraft, ["body"]).reshape(-1, 3)
    for side in (1, -1):
        place = points - (f16.at(side * line, 0, 0)[0], 0, 0)
        on_line = (abs(place[:, 0]) < 1e-5) & (abs(abs(place[:, 2]) - 0.08) < 0.05)
        between = (points[:, 1] > back - 1e-4) & (points[:, 1] < front + 1e-4)
        # The outer strip has 11 corners above and 11 below. The inner one may add none.
        assert len(np.unique(points[on_line & between], axis=0)) == 22


def test_the_guns_opening_lies_on_its_fairing(aircraft):
    faces = triangles(aircraft, ["body"])
    centre = np.array(f16.at(-31.5, 200, 96.6))
    size = np.array((4.0, 19.0, 4.6)) * f16.INCH_M
    near = (faces - centre) / size
    distance = np.linalg.norm(near, axis=2)
    opening = (abs(distance - 1.012) < 1e-3).all(axis=1) & (near[:, :, 0] < 0).all(axis=1)
    assert opening.sum() > 100  # a smooth patch, 1% above the fairing


def test_the_fins_housing_is_closed_below(aircraft):
    """Its end sticks out over the nozzle, so you can look up at it from behind."""
    distances, fronts = first_hits(triangles(aircraft), f16.at(0.5, 533, 114), (0, 0, 1))
    assert fronts.all()
    assert distances[0] < 0.2


def test_the_air_intake_is_open_and_leads_far_back(aircraft):
    faces = triangles(aircraft)
    starts = [f16.at(bl, 100, 66) for bl in (-12, 12)]
    distances, _ = first_hits(faces, starts, (0, -1, 0))
    assert (distances > 3.0).all()  # the mouth is only 1.6 m away
    below = first_hits(faces, f16.at(0, 250, 0), (0, 0, 1))[0]
    assert below[0] == pytest.approx(55.4 * 0.0254, abs=0.05)  # the tunnel's underside


def test_the_shadow_is_as_large_as_the_aircraft(aircraft):
    points, _ = corners(aircraft._shadow)
    assert np.ptp(points[:, 0]) == pytest.approx(9.45, abs=0.02)
    assert np.ptp(points[:, 1]) == pytest.approx(14.52, abs=0.05)


def test_corner_order_agrees_with_the_stored_normals(aircraft):
    """The graphics card uses the corner order to decide which side of a face to draw."""
    for node in aircraft.root.findAllMatches("**/+GeomNode"):
        geom = node.node().getGeom(0)
        points, normals = corners(node)
        index = np.frombuffer(
            geom.getPrimitive(0).getVertices().getHandle().getData(), np.uint32
        ).reshape(-1, 3)
        a, b, c = (points[index[:, i]] for i in range(3))
        agree = np.einsum("ij,ij->i", np.cross(b - a, c - a), normals[index].sum(axis=1))
        assert (agree > 0).mean() > 0.98, node.getName()


def test_left_and_right_are_mirror_images(aircraft):
    points = solid_points(aircraft)
    for low, high in ((-7, -4), (-4, 0), (0, 3.4), (5, 9)):  # not at the gun, on the left only
        part = points[(points[:, 1] > low) & (points[:, 1] < high)]
        assert part[:, 0].max() == pytest.approx(-part[:, 0].min(), abs=1e-4)


def test_a_sheet_faces_away_from_its_inside_point():
    square = np.array([[(0, 0, 1), (1, 0, 1)], [(0, 1, 1), (1, 1, 1)]], float)
    for sheet in square, square[::-1]:
        for from_inside, up in ((False, 1), (True, -1)):
            mesh = SkinBuilder(lambda points: np.asarray(points, float))
            mesh.grid(sheet, (0.5, 0.5, 0), seen_from_inside=from_inside)
            _, normals = corners(NodePath(mesh.node("square")))
            assert (normals[:, 2] == up).all()


def test_curves_pass_through_their_points_without_overshooting():
    line = smooth_curve([(0, 0), (1, 1), (3, 0)], 4)
    assert line[4] == pytest.approx((1, 1))
    values = gentle_interpolation(np.linspace(0, 4, 81), [0, 1, 2, 4], [0, 1, 1, 5])[:, 0]
    assert values[20] == pytest.approx(1)
    assert values[20:41] == pytest.approx(1)  # flat stays flat
    assert (np.diff(values) >= -1e-12).all()


# --- on the screen ---


@pytest.fixture(scope="module")
def studio(base):
    """Pictures of the aircraft alone. Returns photograph(eye, target, field of view, ...)."""
    root = base.render.attachNewNode("studio")
    aircraft = F16Exterior(root)
    root.setShaderInput("view_distance", 40000.0)
    root.setShaderInput("camera_altitude", 500.0)

    def photograph(frame, eye, target, field=30, sun=SUN_DIRECTION, background=(1, 0, 1)):
        aircraft.update(frame.snapshot.state, 500.0)
        aircraft._shadow.hide()
        root.setShaderInput("sun_direction", LVector3f(*sun))
        root.setShaderInput("camera_position", LVector3f(*eye))
        base.setBackgroundColor(*background)
        base.camera.setPos(*eye)
        vertical = abs(eye[0] - target[0]) + abs(eye[1] - target[1]) < 1e-6
        base.camera.lookAt(LVector3f(*target), LVector3f(0, vertical, not vertical))
        base.camLens.setFov(field)
        base.camLens.setNearFar(0.3, 200)
        for _ in range(2):
            base.graphicsEngine.renderFrame()
        picture = base.win.getScreenshot()
        shape = (picture.getYSize(), picture.getXSize(), 3)
        return np.frombuffer(picture.getRamImageAs("RGB"), np.uint8).reshape(shape).astype(int)

    yield photograph
    root.removeNode()


def middle(picture):
    rows, columns, _ = picture.shape
    part = picture[rows // 2 - 3 : rows // 2 + 4, columns // 2 - 3 : columns // 2 + 4]
    return np.median(part, axis=(0, 1))


def test_the_nozzle_really_opens_on_the_screen(studio, make_frame):
    target = f16.at(0, 557, 91)
    heights = []
    for power in (1.0, 0.0):  # closed, and half open; the flame would cover it when fully open
        picture = studio(make_frame(power=power), (-8, target[1], target[2]), target, 12)
        middle_column = picture[:, picture.shape[1] // 2]
        heights.append((middle_column != (255, 0, 255)).any(axis=1).sum())
    assert heights[1] > 1.12 * heights[0]


def test_the_engine_glows_more_with_more_power(studio, make_frame):
    target = f16.at(0, 523, 91)
    reds = [
        middle(studio(make_frame(power=power), (0, -14, 0), target, 10))[0]
        for power in (0.0, 0.6, 1.0)
    ]
    assert reds[0] + 15 < reds[1] < reds[2] - 15


def test_you_can_look_through_the_canopy(studio, make_frame):
    target = f16.at(0, 142, 134)  # above the pilot's knees
    eye = (-8, target[1], target[2])
    red, blue = (
        middle(studio(make_frame(), eye, target, 5, background=colour))
        for colour in ((1, 0, 0), (0, 0, 1))
    )
    assert red[0] > blue[0] + 80
    assert blue[2] > red[2] + 80
    assert red[2] > 10  # but the glass is there


def test_the_greys_are_dark_above_and_light_below(studio, make_frame):
    spot = np.array(f16.at(100, 385, 91))
    fin = np.array(f16.at(0, 505, 185))

    def grey(target, way):
        """Each surface is lit from where we stand."""
        eye = tuple(target + 10 * np.array(way))
        return middle(studio(make_frame(), eye, tuple(target), 4, sun=way)).mean()

    above, below = grey(spot, (0, 0, 1)), grey(spot, (0, 0, -1))
    assert below > 1.4 * above
    assert grey(fin, (-1, 0, 0)) == pytest.approx(above, rel=0.2)  # as on the F-16A photograph


def test_the_underside_is_not_too_dark(studio, make_frame):
    target = np.array(f16.at(100, 385, 91))
    seen = middle(studio(make_frame(), tuple(target - (0, 0, 10)), tuple(target), 4))
    assert 95 < seen.mean() < 150


# --- in the world ---


@pytest.fixture(scope="module")
def world(base):
    view = create_world_view(base, ViewSettings("low", radians(70), 40000.0), "f16")
    yield view
    view.root.removeNode()


def test_the_aircraft_name_chooses_the_model(base, world, monkeypatch):
    assert isinstance(world.aircraft, F16Exterior)
    # Leave out the slow world around it.
    monkeypatch.setattr("f22sim.render.world.Land", lambda root, quality: None)
    monkeypatch.setattr("f22sim.render.world.Sky", lambda root, quality: None)
    for name, kind in (("f16_validation", F16Exterior), ("f22_inspired", Aircraft)):
        view = create_world_view(base, ViewSettings("low", radians(70), 40000.0), name)
        assert type(view.aircraft) is kind
        view.root.removeNode()


def test_the_chase_camera_is_closer_to_the_f16(base, world, make_frame):
    world.update(make_frame())
    assert tuple(base.camera.getPos()) == pytest.approx((0, -21.6, 5.0), abs=1e-4)


@pytest.mark.parametrize("height", [0.5, 50.0])
def test_a_low_flight_prints_nothing(base, world, make_frame, capfd, height):
    controls = ControlOutputs(speedbrake_rad=0.5, leading_edge_flap_rad=0.3)
    world.update(make_frame((0.0, 0.0, -height), roll=20, controls=controls, power=2.0))
    base.graphicsEngine.renderFrame()
    printed = capfd.readouterr()
    assert printed.out + printed.err == ""


def test_the_canopy_and_pilot_are_hidden_in_the_cockpit(world, make_frame):
    parts = [
        world.aircraft.root.find(f"**/{name}")
        for name in ("canopy", "canopy_frame", "cockpit_section")
    ]
    for inside in True, False:
        world.update(make_frame(press=["camera"]))
        assert [part.isHidden() for part in parts] == [inside] * 3
