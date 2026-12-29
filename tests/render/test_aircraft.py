import numpy as np
import pytest
from panda3d.core import GeomVertexReader, NodePath

from f22sim.contracts import ControlOutputs
from f22sim.render.aircraft import LENGTH_M, WINGSPAN_M, Aircraft
from f22sim.render.mesh import MeshBuilder

PITCH_PARTS = ("tail_left", "tail_right")


def corners(node):
    """All corner points and normals of one part, in the part's own axes."""
    points, normals = [], []
    for geom in node.node().getGeoms():
        data = geom.getVertexData()
        for name, target in (("vertex", points), ("normal", normals)):
            reader = GeomVertexReader(data, name)
            while not reader.isAtEnd():
                target.append(tuple(reader.getData3()))
    return np.array(points), np.array(normals)


@pytest.fixture
def aircraft():
    return Aircraft(NodePath("world"))


def back_edge_shift(aircraft, make_frame, part, **controls):
    """How the rearmost corner of a part moves, in model axes (right, forward, up)."""
    node = aircraft.surfaces[part]
    points, _ = corners(node)
    rearmost = points[points[:, 1].argmin()]

    def where(frame):
        aircraft.update(frame.snapshot.state, 500.0)
        return np.array(aircraft.root.getRelativePoint(node, tuple(rearmost)))

    neutral = where(make_frame())
    return where(make_frame(controls=ControlOutputs(**controls))) - neutral


def test_pitching_up_raises_the_back_of_tails_and_nozzles(aircraft, make_frame):
    for part in PITCH_PARTS:
        assert back_edge_shift(aircraft, make_frame, part, tail_symmetric_rad=0.2)[2] > 0.1
    for part in ("nozzle_left", "nozzle_right"):
        assert back_edge_shift(aircraft, make_frame, part, nozzle_pitch_rad=0.2)[2] > 0.1


@pytest.mark.parametrize(
    ("control", "part"), [("tail_differential_rad", "tail"), ("aileron_rad", "aileron")]
)
def test_rolling_right_lowers_left_and_raises_right_back_edges(aircraft, make_frame, control, part):
    left = back_edge_shift(aircraft, make_frame, f"{part}_left", **{control: 0.2})
    right = back_edge_shift(aircraft, make_frame, f"{part}_right", **{control: 0.2})
    assert left[2] < -0.05
    assert right[2] > 0.05


def test_flaperons_go_down_together(aircraft, make_frame):
    for part in ("flaperon_left", "flaperon_right"):
        assert back_edge_shift(aircraft, make_frame, part, flaperon_rad=0.2)[2] < -0.05


def test_yawing_right_moves_both_rudders_to_the_right(aircraft, make_frame):
    for part in ("rudder_left", "rudder_right"):
        assert back_edge_shift(aircraft, make_frame, part, rudder_rad=0.2)[0] > 0.05


def test_left_and_right_move_by_the_same_amount(aircraft, make_frame):
    for control, part in (("tail_symmetric_rad", "tail"), ("flaperon_rad", "flaperon")):
        left = back_edge_shift(aircraft, make_frame, f"{part}_left", **{control: 0.2})
        right = back_edge_shift(aircraft, make_frame, f"{part}_right", **{control: 0.2})
        assert left[2] == pytest.approx(right[2], abs=1e-4)


def test_size_matches_the_published_dimensions(aircraft):
    low, high = aircraft.root.find("**/shape").getTightBounds()
    assert high.x - low.x == pytest.approx(WINGSPAN_M, abs=0.05)
    flames = aircraft.root.findAllMatches("**/flame_*")
    flames.detach()
    low, high = aircraft.root.find("**/shape").getTightBounds()
    assert high.y - low.y == pytest.approx(LENGTH_M, abs=0.05)


def test_afterburner_flame_shows_only_above_full_dry_power(aircraft, make_frame):
    flame = aircraft.root.find("**/flame_left")
    aircraft.update(make_frame(power=1.0).snapshot.state, 500.0)
    assert flame.isHidden()
    aircraft.update(make_frame(power=1.8).snapshot.state, 500.0)
    assert not flame.isHidden()


def test_no_face_is_inside_out(aircraft):
    """The corner order (which decides visibility) agrees with the stored normal, and
    moving parts enclose a positive volume, which is only true if faces point outwards."""
    for node in aircraft.root.findAllMatches("**/+GeomNode"):
        points, normals = corners(node)
        a, b, c = points[0::3], points[1::3], points[2::3]
        assert (np.einsum("ij,ij->i", np.cross(b - a, c - a), normals[0::3]) > 0).all()
        if node.getName().startswith(("tail", "aileron", "flaperon", "rudder", "canopy")):
            assert np.einsum("ij,ij->i", a, np.cross(b, c)).sum() > 0, node.getName()


def test_faces_point_away_from_the_inside():
    mesh = MeshBuilder()
    square = [(0, 0, 1), (0, 1, 1), (1, 1, 1), (1, 0, 1)]
    mesh.face(square, (1, 1, 1, 1), inside=(0.5, 0.5, 0.0))
    mesh.face(square[::-1], (1, 1, 1, 1), inside=(0.5, 0.5, 0.0))
    path = NodePath(mesh.node("square"))
    _, normals = corners(path)
    assert (normals[:, 2] == 1).all()
