"""The forearm link and the shoulder part in falls and walks (link_strength.py), and the figures of LINK_STRENGTH.md."""

import re

import numpy as np
import pytest

import fine_strength as fine
import link_strength as link
import params

SHOULDER, FOREARM = "Rotation_Pitch_SO101", "elbow_to_forearm_roll"


@pytest.fixture(scope="module")
def coarse():
    """The shoulder part on coarse cubes, as printed and without its solid zones."""
    return {zones: link.Link(SHOULDER, 2.0, None if zones else ()) for zones in (True, False)}


def test_the_solid_zones_take_the_load(coarse):
    """The part without them is weaker in the same fall and gives more, or the zones would be for nothing."""
    rows = np.array([[[0, 0, 0, 1.5, 0, 0]], [[0, 0, 0, 0, 0, 1.5]]], np.float32)
    history = np.zeros((2, len(link.BODIES), 6), np.float32)
    history[:, coarse[True].body_index] = rows[:, 0]
    factor = {zones: link.judge_falls(part, {("default", "carry", "0 deg", "x"): history})["default", "carry", "0 deg", "x"][0] for zones, part in coarse.items()}
    assert factor[True] > 1.3 * factor[False]
    assert coarse[True].grams > coarse[False].grams + 4
    assert np.all(coarse[True].give <= coarse[False].give + 1e-6) and coarse[True].give.max() < 0.9 * coarse[False].give.max()


def test_the_idler_takes_no_torque(coarse):
    """A moment about the joint goes into the horn alone: the seat turns, and further than about an axis that both ends hold."""
    assert coarse[True].give[2] > coarse[True].give[1]


def test_opening_the_round_ends_takes_force(coarse):
    newtons, used = coarse[True].opened()
    assert 5 < newtons < 200 and 0 < used < 1
    assert newtons > 1.1 * coarse[False].opened()[0]  # the solid neck is stiffer


def test_a_file_without_the_arms_loads_is_refused(tmp_path):
    np.savez(tmp_path / "loads.npz", **{"walk; nominal, forward, start 1": np.zeros((10, 6))})
    with pytest.raises(ValueError, match="no loads of the arm"):
        link.read_walks(tmp_path / "loads.npz")
    np.savez(tmp_path / "arm.npz", **{"walk; nominal, forward, start 1|arm": np.zeros((10, 7, 6))})
    assert list(link.read_walks(tmp_path / "arm.npz")) == ["nominal"]


def test_a_quicker_step_is_counted_as_one(tmp_path, monkeypatch):
    """The walks say how many rows a foot's step has. Counted in the longer steps of before, a part seems to last longer or shorter than it does."""
    np.savez(tmp_path / "arm.npz", **{"walk; nominal, forward, start 1|arm": np.zeros((10, 7, 6)), "walk; nominal, forward, start 1|step": np.array([123])})
    step, seen = link.steps_of(tmp_path / "arm.npz"), []
    assert step == {"nominal": 123}
    monkeypatch.setattr(link.walk, "places", lambda judge, rows, step: seen.append(step) or ("stress", "points"))
    monkeypatch.setattr(link.walk, "hours", lambda rows, stress, points, curve, step: seen.append(step) or (1.0, None))

    class Part:
        judge, body_index = None, 0
    link.judge_walks(Part, {"nominal": [np.zeros((10, 7, 6))], "before": [np.zeros((10, 7, 6))]}, step)
    assert seen == [123] * 3 + [link.walk.STEP] * 3


def test_zones_lie_in_their_parts(root):
    import trimesh

    for name in (SHOULDER, FOREARM):
        mesh, zones = trimesh.load(root / f"hollow/parts/{name}.stl"), np.array(params.link_zones(name))
        assert len(zones) and np.all(zones[:, 1::2] > zones[:, ::2])
        low, high = mesh.bounds
        assert np.all(zones[:, 1::2] > low) and np.all(zones[:, ::2] < high), name  # no box beside the part
    boxes = np.array(params.link_zones(FOREARM))
    assert np.allclose(boxes / 2, np.round(boxes / 2)) and len(boxes) == 390  # blocks of 2 mm
    blocks = [tuple(b) for z in (boxes / 2).round().astype(int) for b in np.argwhere(np.ones(z[1::2] - z[::2], bool)) + z[::2]]
    assert len(blocks) == len(set(blocks)) == 1486  # none overlaps another


def test_boxes_that_touch_leave_no_slit():
    """On 0.4 mm cubes whole rows of centres lie on the faces between boxes: left out, they made slits of infill that cracked within the hour."""
    points = np.array([(1.0, y, 1.0) for y in np.arange(-0.4, 4.5, 0.4)])
    inside = link.in_zones(points, [(0.0, 2.0, 0.0, 2.0, 0.0, 2.0), (0.0, 2.0, 2.0, 4.0, 0.0, 2.0)])
    assert np.any(np.isclose(points[:, 1] / 2, np.round(points[:, 1] / 2))) and inside.tolist() == [0.0 <= y < 4.0 for y in points[:, 1].round(6)]


def rows(text, first):
    return [[c.strip() for c in line.strip("|").split("|")] for line in text.splitlines() if line.startswith(f"| {first} |")]


def test_the_page_gives_the_records_figures(root):
    record, page = ((root / "hollow" / name).read_text(encoding="utf-8") for name in ("link_strength.txt", "LINK_STRENGTH.md"))
    falls = {}
    for name in (SHOULDER, FOREARM):
        for cells in rows(record, name):
            if cells[1] in ("default", "stiffer"):
                falls.setdefault((name, cells[1]), []).append((int(cells[2]), float(cells[3]), int(cells[6])))
            else:
                hours = next(r for r in rows(page, f"`{name}`, now") if r[1] == cells[1])
                assert hours[2] == cells[2], (name, cells[1])  # both cube sizes, design hours
    for (name, contact), by_size in falls.items():
        said = next(r for r in rows(page, f"`{name}`, now") if r[1] == contact)
        assert [int(said[2]), float(said[3]), int(said[4])] == [by_size[-1][0], min(v[1] for v in by_size), max(v[2] for v in by_size)], (name, contact)
    ordinary = falls[FOREARM, "default"]
    assert falls[SHOULDER, "default"][0][2] == falls[SHOULDER, "stiffer"][0][2] == 0 and 5 < min(v[0] / v[2] for v in ordinary) < 11  # "about one in seven"


def test_the_robot_model_gives_as_the_parts_do(root):
    """The springs of the falls' robot are the give that this program finds for the two parts, to a tenth."""
    record = (root / "hollow/link_strength.txt").read_text(encoding="utf-8")
    for name in (SHOULDER, FOREARM):
        found = re.search(rf"{name}: .* turns ([\d., ]+) degrees per N m", record)[1]
        assert np.allclose([float(v) for v in found.split(", ")], link.GIVE_DEG[link.LINKS[name][0]], rtol=0.1), name
