"""The fine cubes' solver against the study's own, and the averaged factor on stresses whose answer is known."""
import shutil

import numpy as np
import pytest
import trimesh

import fine_strength as fine
import strength

s = fine.s
pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="fine_solver.c needs gcc")


@pytest.fixture(scope="module")
def bracket():
    """An L of cubes with soft and stiff ones, held at one end."""
    cells = np.array([(i, j, k) for i in range(12) for j in range(5) for k in range(12) if i < 4 or k < 5])
    modulus = np.where(np.random.default_rng(1).random(len(cells)) < 0.5, 3000.0, 43.0)
    return cells, modulus


def test_the_solver_agrees_with_the_studys(bracket):
    cells, modulus = bracket
    h = 0.7
    body = fine.Cubes(h, np.zeros(3), cells, modulus, lambda nodes: nodes[:, 0] < 1e-6, coarsest=150)
    end = np.flatnonzero(body.nodes[:, 0] > 12 * h - 1e-6)
    loads = [(end, np.tile(force, (len(end), 1))) for force in np.eye(3)]
    moves = body.solve(loads, tol=1e-9)
    body.free()

    class Plain(s.Voxels):
        def __init__(self):
            self.h, self.nodes = h, body.nodes
            self.freedoms = (3 * body.corners[:, :, None] + np.arange(3)).reshape(-1, 24)
            self.assemble(self.freedoms, modulus, h)

    plain = Plain()
    plain.clamp(body.fixed)
    for k, (where, force) in enumerate(loads):
        whole = np.zeros((len(body.nodes), 3))
        whole[where] = force
        assert np.allclose(moves[:, :, k], plain.solve(whole, tol=1e-10), rtol=0, atol=2e-5 * abs(moves[:, :, k]).max())


def test_an_even_pull_reads_the_same_in_a_cube_and_in_the_average():
    centres = np.array(list(np.ndindex(12, 12, 12))) * 0.5
    stress = np.zeros((len(centres), 6, 1))
    stress[:, 1, 0] = strength.YIELD_Z_MPA / 2  # across the layers
    (cube, _), (average, _, across) = fine.weakest(stress, [[1.0]], centres, np.ones(len(centres)), 0.5)
    assert cube == pytest.approx(2) and average == pytest.approx(2) and across


def test_the_average_takes_the_plastic_within_its_radius_and_no_more():
    """One cube at ten times the stress of the rest: it counts by the volume of the ball that it fills."""
    h = 0.5
    centres = np.array(list(np.ndindex(12, 12, 12))) * h
    stress = np.full((len(centres), 1), 1.0) * np.eye(6)[1][None]
    middle = np.flatnonzero(np.all(centres == 3.0, axis=1))[0]
    stress[middle] *= 10
    ball = 4 / 3 * np.pi * fine.AVERAGE_MM**3 / h**3  # in cubes; the middle one lies in it whole
    assert fine.share_of_ball(centres - centres[middle], h).sum() == pytest.approx(ball, rel=0.02)
    (cube, where), (average, _, _) = fine.weakest(stress[:, :, None], [[1.0]], centres, np.ones(len(centres)), h)
    assert cube == pytest.approx(strength.YIELD_Z_MPA / 10) and np.array_equal(where, centres[middle])
    means = stress[:, 1] @ fine.share_of_ball(centres - centres[middle], h) / ball
    assert average == pytest.approx(strength.YIELD_Z_MPA / means, rel=0.02)


def test_the_average_beside_a_sharp_corner_hangs_little_on_the_mesh():
    """A stress that rises as 1 / sqrt(distance) towards an edge, as at a sharp inside corner: the single cube does not settle, the average does."""
    single, averaged = [], []
    for h in (0.5, 0.42, 0.375, 0.3):
        n, high = int(np.ceil(2.5 / h)), int(np.ceil(2.5 / h))
        centres = (np.array([c for c in np.ndindex(2 * n, 2 * n, high) if c[0] >= n or c[1] >= n]) - (n, n, 0) + 0.5) * h  # three quadrants of plastic round the edge
        stress = np.zeros((len(centres), 6, 1))
        stress[:, 1, 0] = 10 / np.sqrt(np.hypot(centres[:, 0], centres[:, 1]))
        (cube, _), (average, _, _) = fine.weakest(stress, [[1.0]], centres, np.ones(len(centres)), h)
        single.append(cube)
        averaged.append(average)
    assert single[0] / single[-1] > 1.25
    assert averaged[1] / averaged[-1] < 1.08 and averaged[0] / averaged[-1] < 1.18  # what is left is the cubes', and 0.5 mm ones are large for this ball


def test_beside_a_crack_the_average_reads_the_published_points_stress_or_more():
    """The field round the tip of a crack that opens across the layers. The theory's point method reads the stress LENGTH_MM / 2 ahead of the tip."""
    point = strength.YIELD_Z_MPA / (10 / np.sqrt(fine.LENGTH_MM / 2))
    for h, limit in ((fine.ROUND_CUBES_MM["upper"], 1.0), (fine.ROUND_CUBES_MM["foot"], 1.0), (0.5, 1.08)):  # the coarse cubes are only compared with the finer
        n = int(np.ceil(2.5 / h))
        centres = (np.array(list(np.ndindex(2 * n, 2 * n, n))) - (n, n, 0) + 0.5) * h
        far, turn = np.hypot(centres[:, 0], centres[:, 1]), np.arctan2(centres[:, 1], centres[:, 0])
        stress = np.zeros((len(centres), 6, 1))
        near = 10 / np.sqrt(far) * np.cos(turn / 2)
        stress[:, 0, 0] = near * (1 - np.sin(turn / 2) * np.sin(1.5 * turn))
        stress[:, 1, 0] = near * (1 + np.sin(turn / 2) * np.sin(1.5 * turn))
        stress[:, 3, 0] = near * np.sin(turn / 2) * np.cos(1.5 * turn)
        _, (average, _, _) = fine.weakest(stress, [[1.0]], centres, np.ones(len(centres)), h)
        assert 0.95 * point < average < limit * point, h


def test_a_sliver_of_wall_in_the_air_cannot_decide():
    """A ball that holds one half-empty cube and air reads that cube alone, however high its stress; it is not judged."""
    h = 0.5
    block = np.array(list(np.ndindex(10, 10, 6)), float) * h
    centres = np.vstack([block, [[2.0, 2.0, 3.5]]])  # one cube on stilts, a cube's height above the block
    stress = np.zeros((len(centres), 6, 1))
    stress[:, 1, 0] = 1.0
    stress[-1] *= 25
    (cube, _), (average, _, _) = fine.weakest(stress, [[1.0]], centres, np.r_[np.ones(len(block)), 0.5], h)
    assert cube == pytest.approx(strength.YIELD_Z_MPA / 25)
    assert average > 0.6 * strength.YIELD_Z_MPA


def test_a_squeeze_across_the_layers_parts_them_only_in_the_upper_part():
    squeezed = np.array([0, -strength.YIELD_Z_MPA, 0, 0, 0, 0.0])
    assert fine.indices(squeezed)[1] == pytest.approx(1) and fine.indices(squeezed, squeeze_parts=False)[1] == 0
    pulled = -squeezed
    assert fine.indices(pulled)[1] == fine.indices(pulled, squeeze_parts=False)[1] == pytest.approx(1)


def test_the_length_is_the_one_the_sources_give():
    """(K / strength)^2 / pi between the layers, with the weakest bond that was found measured, and the other study's lowest energy above it."""
    length = lambda toughness: 1000 * (toughness / strength.YIELD_Z_MPA) ** 2 / np.pi  # MPa m^0.5 to mm
    assert fine.LENGTH_MM == pytest.approx(length(1.18), abs=0.01)
    assert length(np.sqrt(740 * s.E_PLASTIC_MPA * 1e6 / (1 - s.POISSON**2)) / 1e6) > 1.8 * fine.LENGTH_MM  # 0.74 kJ/m2, plane strain


def test_a_part_held_between_the_coarser_levels_nodes_settles():
    """The forearm link on its thin discs had not settled after 500 steps: no coarser level had a node on them, so the solver's first guess floated."""
    cells = np.argwhere(np.ones((40, 6, 6), bool))
    body = fine.Cubes(1.0, np.zeros(3), cells, np.full(len(cells), 3000.0), lambda nodes: nodes[:, 0] == 3, coarsest=150)
    end = np.flatnonzero(body.nodes[:, 0] == 40)
    body.solve([(end, np.tile(force, (len(end), 1))) for force in np.eye(3)], limit=40)
    body.free()


def test_a_rigid_box_clamped_to_the_part_passes_on_what_acts_on_it(bracket):
    """Its nodes move as one, its forces add up to 1 N and 1 N m, and the same forces on the part without the box give the same moves."""
    cells, modulus = bracket
    h, end = 0.7, lambda nodes: nodes[:, 0] < 1e-6
    box = lambda nodes: (nodes[:, 0] > 9 * h - 1e-6) & (np.abs(nodes[:, 1] - 2.5 * h) > 2 * h)
    body = fine.Cubes(h, np.zeros(3), cells, modulus, lambda nodes: end(nodes) | box(nodes), coarsest=150)
    tied, centre = np.flatnonzero(box(body.nodes)), np.array([8.0, 2.0, 1.0])
    moves, forces = fine.clamped_units(body, tied, centre)
    body.free()
    arm = body.nodes[tied] - centre
    assert np.allclose(forces.sum(axis=0), np.eye(3, 6), atol=1e-6)
    assert np.allclose(np.cross(arm[:, :, None], forces, axis=1).sum(axis=0), 1000 * np.eye(3, 6, 3), atol=1e-3)
    first = np.c_[np.tile(np.eye(3), (len(tied), 1)), -np.array([np.cross(a, np.eye(3)).T for a in arm]).reshape(-1, 3)]
    left = np.linalg.lstsq(first, moves[tied].reshape(-1, 6), rcond=None)[1]
    assert np.all(left < 1e-8 * (moves[tied] ** 2).sum(axis=(0, 1)))
    free = fine.Cubes(h, np.zeros(3), cells, modulus, end, coarsest=150)
    again = free.solve([(tied, forces[:, :, k]) for k in range(6)], tol=1e-8)
    free.free()
    assert np.allclose(again, moves, rtol=0, atol=1e-3 * abs(moves).max(axis=(0, 1)))


def test_the_mounts_loads_add_up_to_what_was_asked():
    nodes = np.random.default_rng(2).random((200, 3)) * 30

    class Body:
        pass

    body = Body()
    body.nodes, body.weight = nodes, np.random.default_rng(3).random(200) * (nodes[:, 0] > 10)
    force, moment, centre = np.array([1.0, -2.0, 3.0]), np.array([40.0, 5.0, -60.0]), np.array([3.0, 4.0, 5.0])
    rows, each = fine.spread(body, force, moment, centre)
    assert np.allclose(each.sum(axis=0), force) and np.allclose(np.cross(nodes[rows] - centre, each).sum(axis=0), moment)


def test_the_slabs_give_the_same_cubes_as_the_studys_grid(monkeypatch):
    """A tube on its side, cut into slabs of eight layers, in both models of the print."""
    monkeypatch.setattr(fine, "CELLS_AT_ONCE", 1)
    tube = trimesh.creation.annulus(6.0, 11.0, 18.0, sections=64, transform=trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    for layers in (None, fine.params.part_layers(fine.NAME)):
        low, cells, skin, core = fine.grid(tube, 1.0, 1.35, layers)
        first, _, theirs, their_skin, their_core = strength.grid(tube, 1.0, 1.35, layers)
        assert np.array_equal(low, first) and np.array_equal(cells, theirs) and len(cells) > 1000
        assert np.allclose(skin, their_skin, atol=1e-6) and np.allclose(core, their_core, atol=1e-6)


def test_the_mounts_solid_zones_and_layers_are_in_the_cubes():
    body = fine.mount(1.5, True)
    skin, core, centres = body.skin.copy(), body.core.copy(), body.centres.copy()
    body.free()
    for x0, x1, y0, y1, z0, z1 in fine.params.MOUNT_ZONES_MM:
        inside = np.all((centres > np.array([x0, y0, z0]) + 0.8) & (centres < np.array([x1, y1, z1]) - 0.8), axis=1)
        assert core[inside].sum() == 0, (x0, y0, z0)  # solid: no infill is left there
    assert core.sum() > 0.2 * skin.sum()  # and there is infill elsewhere


def test_the_mounts_upper_part_reads_as_in_strength_py():
    """The same cube, loads and model of the print through the other solver: the most stressed cube above UPPER_ABOVE_MM."""
    name, h = fine.NAME, 1.5
    stress, centres, centre, _ = strength.unit_cases(h, layers=fine.params.part_layers(name), modifier="print", sliver=0)
    above = centres[:, 2] > fine.UPPER_ABOVE_MM
    for load in np.array([(80, 10, 60, 5, 10, 2), (10, 60, -40, 12, 3, 4)], float):  # N and N m about each program's own point
        shifted = np.r_[load[:3], load[3:] + np.cross(fine.SEAT_CENTRE_MM - centre, load[:3]) / 1000]
        old = strength.judge(np.r_[shifted, 0, 0, 0][None], stress[:, above])[0]
        (cube, _), _ = fine.upper_half(h, True, {"one": [load]})[0]["one"]
        assert 1 / cube == pytest.approx(max(old[2], old[3]), rel=0.1)


def test_the_foot_gives_way_as_in_saddle_loads():
    """Its contacts, screws and hold are those of saddle_loads.Mount: the same places and areas, the same flexibility where it counts.
    The middle of a patch differs by part of a cube of 2 mm, since the pressure here slopes between patches (slopes()) and both weigh it
    by the plastic behind. It is most, 1.3 mm along a patch of 13 mm, where the plug's solid front corner ends within it."""
    import saddle_loads as saddle

    h = 2.0
    foot, mount = fine.Foot(h, True), saddle.Mount(h)
    assert list(foot.places) == list(mount.places) and np.allclose(foot.areas, mount.areas)
    assert np.abs(np.subtract(foot.points, mount.points)).max() < 0.75 * h
    ratio, size = foot.flexibility / mount.flexibility, np.abs(mount.flexibility) / np.abs(mount.flexibility).max()
    assert np.allclose(ratio[size > 0.2], 1, atol=0.06)
    assert np.mean(np.abs(ratio[size > 0.05] - 1) < 0.1) > 0.95


def test_the_pressure_on_a_face_does_not_jump_between_its_patches():
    import saddle_loads as saddle

    patches = list(saddle.patches())
    shares = fine.slopes(patches)
    heel = [k for k, patch in enumerate(patches) if patch[0] == "heel"]
    first, last = np.min([patches[k][3] - patches[k][4] for k in heel], axis=0), np.max([patches[k][3] + patches[k][4] for k in heel], axis=0)
    line = np.linspace(first + 1e-6, last - 1e-6, 400)  # from corner to corner of the face
    parts_of = np.array([shares[k](line) for k in heel])
    assert np.allclose(parts_of.sum(axis=0), 1)  # an even force on every patch is an even pressure on the face
    assert np.abs(np.diff(parts_of, axis=1)).max() < 0.05  # and no patch's share jumps anywhere
    assert all(shares[k](patches[k][3][None])[0] == 1 for k in range(len(patches)))


def test_what_a_contact_presses_on_is_left_out_and_the_hooks_root_is_not():
    parts, saddle_x = fine.parts, fine.parts.BLOCK_REAR_MM - fine.parts.HOOK_RIB_GAP_MM
    rib = np.mean(parts.HOOK_RIBS_MM[1])
    root = [saddle_x - 1.0, rib, parts.HOOK_FACE_TOP_MM + 0.5]
    deep = [saddle_x - parts.HOOK_MM + 1.0, rib, 82.0]
    assert fine.under_a_push(np.array([[saddle_x - 0.5, rib, 82.0], root, deep])).tolist() == [True, False, False]


def test_a_fall_that_nothing_holds_is_not_read_as_a_stress(monkeypatch):
    import saddle_loads as saddle

    foot = object.__new__(fine.Foot)
    monkeypatch.setattr(saddle, "WORKERS", 1)
    monkeypatch.setattr(saddle, "flexible_contact", lambda *a, **k: (np.zeros(3), np.inf))
    foot.flexibility = foot.places = foot.points = foot.pushes = foot.areas = None
    with pytest.raises(ValueError, match="nothing holds the mount"):
        foot.judge([np.zeros(6)], saddle.GAPS_MM["as drawn"])


def test_each_fall_is_read_at_its_own_weakest_place(monkeypatch):
    """Two loads that each pull at another place, one ten times the other: each gets its own place's factor. A fall that nothing holds gets 0."""
    import saddle_loads as saddle

    h = 0.5
    foot = object.__new__(fine.Foot)
    foot.h, foot.centres = h, np.array(list(np.ndindex(60, 20, 20)), float) * h + (100, 100, 100)
    foot.skin, foot.stress = np.ones(len(foot.centres)), np.zeros((len(foot.centres), 6, 2), np.float32)
    left = foot.centres[:, 0] < 115
    foot.stress[left, 1, 0] = 10.0
    foot.stress[~left, 1, 1] = 1.0
    monkeypatch.setattr(fine.Foot, "solve", lambda self, loads, gaps: (np.array(loads)[:, :2], np.where(np.array(loads)[:, 0] < 0, np.inf, 0.5)))
    falls = {("stiffer", "carry", "0 deg", "limp"): [[1, 0]], ("stiffer", "carry", "30 deg", "limp"): [[0, 1]], ("default", "walking", "0 deg", "limp"): [[-1, 0]]}
    each = foot.each({name: np.array(load, float) for name, load in falls.items()}, saddle.GAPS_MM["as drawn"])
    assert [each[name][0] for name in falls] == pytest.approx([strength.YIELD_Z_MPA / 10, strength.YIELD_Z_MPA, 0.0], rel=0.01)
    assert each["stiffer", "carry", "0 deg", "limp"][1][0] < 115 < each["stiffer", "carry", "30 deg", "limp"][1][0]
    assert [each[name][2] for name in falls] == [0.5, 0.5, np.inf]


def test_a_cut_out_reads_as_the_whole_mount(monkeypatch):
    """On the same cubes the piece round one place, beside the yaw servo, takes the whole mount's stresses, seat loads included."""
    h = 1.5
    whole = fine.mount(h, True)
    spot = whole.nodes.min(axis=0) + h * np.round((np.array([-30.1, 12.8, 142.6]) - whole.nodes.min(axis=0)) / h)
    pick = np.flatnonzero(np.all(np.abs(whole.centres - spot) < fine.CUT_REACH_MM - fine.CUT_EDGE_MM, axis=1))
    theirs = whole.stress(whole.solve(fine.seat_units(whole)), pick)
    centres = whole.centres[pick]
    whole.free()
    assert np.any(whole.weight[whole.corners[pick]] > 0) and len(pick) > 50  # some of the servo's forces act inside
    seen = {}

    class Keep(fine.Judge):
        def __init__(self, stress, centres, skin, h, leave=None):
            seen.update(zip(map(tuple, np.round(centres, 3)), stress))
            self.leave = leave

        def weakest(self, loads):
            return len(loads)

    monkeypatch.setattr(fine, "CUT_FROM_MM", h)
    monkeypatch.setattr(fine, "CUT_CUBES_MM", (h,))
    monkeypatch.setattr(fine, "Judge", Keep)
    assert fine.cut_out(spot, {"one": [[0] * 6]}) == {h: {"one": 1}}
    both = [(mine, seen[tuple(np.round(centre, 3))]) for centre, mine in zip(centres, theirs) if tuple(np.round(centre, 3)) in seen]
    assert len(both) > 0.6 * len(pick)  # cubes with almost no wall are not judged
    mine, cut = map(np.array, zip(*both))
    assert np.abs(mine - cut).max() < 0.01 * np.abs(mine).max(axis=(0, 1)).max()


def test_what_no_face_of_a_window_holds_is_left_out():
    """A cube in a hollow box touches nothing: in a window round it alone it would float."""
    box, hollow, loose = (trimesh.creation.box([edge] * 3) for edge in (30.0, 24.0, 4.0))
    hollow.invert()
    low, cells, *_ = fine.grid(trimesh.util.concatenate([box, hollow, loose]), 1.0, 1.35, window=(np.full(3, -8.0), np.array([8.0, 8.0, 14.0])))
    assert np.all(low == -8) and len(cells) and np.all(low[2] + cells[:, 2] >= 12)


def test_the_places_read_leave_none_out_that_is_worse():
    """Against every cube and corner of a block with a random field: the lowest average is found."""
    h, rng = 0.375, np.random.default_rng(1)
    centres = np.array(list(np.ndindex(24, 24, 24)), float) * h
    stress = np.abs(rng.normal(size=(len(centres), 6, 1))) * np.array([0, 1, 0, 0, 0, 0])[None, :, None]
    judge = fine.Judge(stress, centres, np.ones(len(centres)), h)
    corners = np.unique(np.round((centres[:, None] + h * (np.array(list(np.ndindex(2, 2, 2))) - 0.5)).reshape(-1, 3), 4), axis=0)
    means, filled = judge.average(np.vstack([centres, corners]))
    lowest = strength.YIELD_Z_MPA / means[filled >= fine.LEAST_WALL, 1, 0].max()
    assert judge.weakest([[1.0]])[1][0] <= 1.05 * lowest


def test_the_falls_all_round_are_falls_py_with_other_directions(monkeypatch):
    import sys

    sys.path.insert(0, str(strength.HERE.parent / "spikes" / "falls"))
    import falls

    monkeypatch.setattr(falls, "CONTACTS", {"default": 0.02})
    known = strength.fall_loads(fine.SEAT_CENTRE_MM, carry=True)
    before = falls.PUSH_N, falls.DIRECTIONS, falls.run, falls.CONTACTS
    monkeypatch.setattr(fine, "ROUND", {"directions": 4, "pushes": (1.0,), "contacts": {}})
    histories, sinks = fine.all_round()
    assert (falls.PUSH_N, falls.DIRECTIONS, falls.run, falls.CONTACTS) == before
    assert len(histories) == len(sinks["default"]) >= 0.8 * len(known) and min(sinks["default"]) > 1
    for (contact, stance, direction, option), trace in histories.items():
        if direction == "0 deg":
            assert np.allclose(trace, known[contact, stance, "forward", option.split(",")[0]], rtol=1e-6, atol=1e-6)
    import saddle_loads as saddle

    fall, trace = next(iter(fine.about(histories, saddle.CENTRE).items()))
    there = strength.fall_loads(saddle.CENTRE, carry=True)[fall[0], fall[1], "forward", fall[3].split(",")[0]]
    assert np.allclose(trace, there, rtol=1e-6, atol=1e-3)


def test_another_method_is_another_stamp(monkeypatch):
    now, read = fine.method_judged(), fine.Path.read_text

    def changed(name, old, new):
        def text(self, encoding=None):
            source = read(self, encoding=encoding)
            assert self.name != name or old in source
            return source.replace(old, new) if self.name == name else source
        monkeypatch.setattr(fine.Path, "read_text", text)
        return fine.method_judged()

    assert changed("fine_strength.py", "import argparse\n", "# a remark\nimport argparse  # another\n\n") == now
    assert changed("fine_strength.py", "LEAST_WALL = 0.3", "LEAST_WALL = 0.0") != now
    assert changed("saddle_loads.py", "GAPS_MM =", "GAPS_MM = dict() or") != now
