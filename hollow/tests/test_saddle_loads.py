"""The saddle has to keep the neck screws within their allowance, and its contacts may only push."""
from itertools import product

import numpy as np
import pytest

import saddle_loads as saddle


@pytest.fixture(scope="module")
def groups():
    return saddle.fall_groups(saddle.strength.fall_loads(saddle.CENTRE, carry=True))


def test_screws_stay_within_their_allowance_in_every_simulated_fall(groups):
    assert len(groups) == 4
    held, bare = saddle.limit_problem(), saddle.limit_problem(saddle.SADDLE)
    ribs = saddle.limit_problem(("hook",))  # only the hook's two ribs touch the block, not its whole face
    for (contact, _), loads in groups.items():
        assert max(saddle.limit_share(load, held) for load in loads) < (0.4 if contact == "default" else 0.9)
        assert max(saddle.limit_share(load, ribs) for load in loads) < (0.4 if contact == "default" else 1.0)
    # the control: the socket alone, which is what the mount had before, does not
    assert max(saddle.limit_share(load, bare) for load in groups[("default", "parked or reaching")]) > 1.5


def test_contacts_only_push():
    problem = saddle.limit_problem()
    back = saddle.wrench((saddle.parts.PLUG_X_MM[0], 0, 63), (100, 0, 0))
    hook = saddle.wrench((saddle.parts.BLOCK_REAR_MM, 0, next(p[3][2] for p in saddle.patches() if p[0] == "hook")), (-100, 0, 0))
    for load in (back, hook):
        assert saddle.limit_share(load, problem) == pytest.approx(0, abs=1e-9)
    lift = saddle.wrench(saddle.CENTRE, (0, 0, -400))  # nothing but the screws holds the mount down
    assert saddle.limit_share(lift, problem) == pytest.approx(100 / saddle.ALLOWANCE_N, rel=0.02)


def rigid_case(saddle_too=True):
    rows = [p for p in saddle.patches() if saddle_too or p[0] not in saddle.SADDLE]
    places = [p[0] for p in rows]
    points = [p[3] for p in rows]
    pushes = [p[2] * np.eye(3)[p[1]] for p in rows]
    areas = [np.prod(2 * p[4][p[4] > 0]) for p in rows]
    for screw in saddle.SCREWS:
        for axis in (0, 2):
            places.append("screw")
            points.append(screw)
            pushes.append(np.eye(3)[axis])
            areas.append(1.0)
    return dict(flexibility=np.zeros((len(places),) * 2), places=np.array(places), points=points, pushes=pushes, areas=np.array(areas))


def test_flexible_contact_balances_the_load_and_caps_the_screws(groups):
    case, gaps = rigid_case(), saddle.GAPS_MM["as drawn"]
    balance = np.array([saddle.wrench(p, f) for p, f in zip(case["points"], case["pushes"])]).T
    screw = case["places"] == "screw"
    for load in groups[("default", "parked or reaching")][::10]:
        force, slip = saddle.flexible_contact(load, gaps=gaps, **case)
        np.testing.assert_allclose(balance @ force, load, atol=0.02 * np.linalg.norm(load) + 1)
        assert force[~screw].min() >= 0
        assert np.hypot(*force[screw].reshape(-1, 2).T).max() <= 1.01 * saddle.ALLOWANCE_N
        assert 0 <= slip < 1.2  # mm, for a mount that does not bend


def test_without_the_saddle_a_fall_leaves_nothing_to_hold_the_mount(groups):
    case, gaps = rigid_case(saddle_too=False), saddle.GAPS_MM["no gaps"]
    worst = max(groups[("stiffer", "parked or reaching")], key=lambda load: saddle.limit_share(load, saddle.limit_problem(saddle.SADDLE)))
    assert saddle.flexible_contact(worst, gaps=gaps, **case)[1] == np.inf


def test_the_contacts_lie_where_the_trunk_has_faces():
    """Each patch is probed from the mount's side: the trunk's mesh is there, at the gap that is called as drawn."""
    from test_neck_mount import trunk_meshes

    block = next(part for name, part in trunk_meshes() if name == "trunk_top")
    drawn = dict(zip(saddle.PLACES, saddle.DRAWN_MM))
    for place, axis, push, centre, size in saddle.patches():
        toward = -push * np.eye(3)[axis]
        start = np.array([centre + share * size for share in ((0, 0, 0), (0.9, 0.9, 0.9), (-0.9, -0.9, -0.9), (0.9, -0.9, 0.9), (0.9, 0.9, -0.9))]) - toward
        hits, rays, _ = block.ray.intersects_location(start, np.tile(toward, (len(start), 1)), multiple_hits=False)
        assert len(rays) == len(start), (place, centre)
        gaps = (hits - start[rays]) @ toward - 1
        if place == "floor":  # four screw heads of the trunk leave small pockets in it
            gaps = gaps[gaps < 1]
            assert len(gaps) >= 3
        assert gaps.min() == pytest.approx(drawn[place], abs=0.02), (place, centre)
        assert gaps.max() < drawn[place] + 0.12, (place, centre)  # the block's top has a groove 0.1 mm deep


def test_slivers_of_wall_are_left_out_only_where_walls_are_not_whole_cells():
    from types import SimpleNamespace

    import strength

    body = SimpleNamespace(skin=np.array([0.0, 0.04, 0.2, 1.0]))
    assert strength.judged_cubes(body, None).tolist() == [False, True, True, True]
    assert strength.judged_cubes(body, (1, 0.8)).tolist() == [False, False, True, True]
    assert strength.judged_cubes(body, (1, 0.8), sliver=0).tolist() == [False, True, True, True]
    assert strength.judged_cubes(body, (1, 0.8), sliver=1 / 3).tolist() == [False, False, False, True]


def bare_contacts(mount):
    """The patches that the mount does not fill: of five points each has to lie on its face, but for two where a driver's bore runs through the saddle."""
    bare = []
    for place, axis, push, centre, size in saddle.patches():
        away = -push * np.eye(3)[axis]
        corners = np.unique([centre + 0.9 * np.array(share) * size for share in product((-1, 1), repeat=3)], axis=0)
        start = np.vstack([centre, corners]) + away
        assert len(start) == 5
        hits, rays, _ = mount.ray.intersects_location(start, np.tile(-away, (len(start), 1)), multiple_hits=False)
        on_face = np.unique(rays[np.abs((start[rays] - hits) @ away - 1) < 0.03])
        if len(on_face) < len(start) - (2 if place == "heel" else 0):
            bare.append((place, *centre.round(1)))
    return bare


def test_the_contacts_lie_where_the_mount_has_faces(root):
    """The other side of each patch. The control is a plug whose front corners are cut off, as a rounding does."""
    import trimesh

    mount = trimesh.load(root / "hollow" / "parts" / "neck_socket_mount.stl")
    assert bare_contacts(mount) == []
    x, y = saddle.parts.PLUG_X_MM[1], saddle.parts.PLUG_HALF_MM
    cut = mount.slice_plane((x - 1.8, y, 60), (-1, -1, 0), cap=False)
    assert bare_contacts(cut)
