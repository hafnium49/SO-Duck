"""The trunk's two brackets: that they fit, that their screws hold and can be driven, and that the page about them says what was computed."""

import re
from pathlib import Path

import numpy as np
import pytest
import trimesh

import params
import parts
import trunk_brackets as study

HOLLOW = Path(__file__).resolve().parents[1]
SIDES = ("left", "right")
SERVO_FACE_MM = 80.99  # upstream's drawing: the top of a hip yaw servo's case under the trunk's plate, its holes 5 mm deep
SERVO_HOLE_MM = 5.0
INNER, OUTER, SIDEWAYS = 12, 10, 12  # lengths of the screws, as hollow/BUILD.md lists them


@pytest.fixture(scope="module")
def brackets():
    return {side: trimesh.load(HOLLOW / f"parts/trunk_bracket_{side}.stl") for side in SIDES}


@pytest.fixture(scope="module")
def mount():
    return trimesh.load(HOLLOW / "parts/neck_socket_mount.stl")


@pytest.fixture(scope="module")
def page():
    return " ".join((HOLLOW / "TRUNK_BRACKETS.md").read_text(encoding="utf-8").split())


@pytest.fixture(scope="module")
def record():
    return (HOLLOW / "trunk_brackets.txt").read_text(encoding="utf-8")


def gap(mesh, others):
    """Smallest distance from points on the mesh to the others, a few at a time: against triangles as large as the roof's a search keeps very many candidates."""
    points = np.vstack([mesh.vertices, mesh.sample(3000)])
    return min(trimesh.proximity.closest_point(other, some)[1].min() for other in others for some in np.array_split(points, len(points) // 200 + 1))


def inside(mesh, points):
    return any(mesh.contains(some).any() for some in np.array_split(points, len(points) // 200 + 1))


def test_the_brackets_are_mirror_images(brackets):
    left, right = (brackets[side] for side in SIDES)
    assert left.is_watertight and right.is_watertight
    assert np.allclose(left.bounds[:, [0, 2]], right.bounds[:, [0, 2]], atol=0.01) and np.allclose(left.bounds[:, 1], -right.bounds[::-1, 1], atol=0.01)
    assert left.volume == pytest.approx(right.volume, rel=1e-3)


def test_the_roof_goes_on_over_them(brackets):
    """Straight down, from 20 mm above to its place."""
    roof = study.duck_part("body_middle_top")
    for side, bracket in brackets.items():
        gaps = []
        for lifted in (0, 1, 3, 8, 20):
            above = roof.copy()
            above.apply_translation([0, 0, lifted])
            gaps.append(gap(bracket, [above]))
        assert min(gaps) > 1.0, (side, np.round(gaps, 2))


def test_they_lie_on_the_plate_and_beside_the_mount(brackets, mount):
    for side, bracket in brackets.items():
        assert bracket.bounds[0, 2] == pytest.approx(parts.BLOCK_TOP_MM, abs=0.02)
        points = np.vstack([bracket.vertices, bracket.sample(3000)])
        assert not inside(mount, points), side
        assert 0.03 < gap(bracket, [mount]) < 0.2, side
        plate = study.duck_part("trunk_top")
        assert not inside(plate, points + [0, 0, 0.05]), side


def test_the_screws_reach_and_do_not_hit_the_bottom():
    for seat, length in ((parts.BRACKET_SEAT_MM, INNER), (parts.BRACKET_BASE_MM, OUTER)):
        into = length - seat - (parts.BLOCK_TOP_MM - SERVO_FACE_MM)
        assert 2.7 <= into <= SERVO_HOLE_MM - 0.5, (length, into)
        assert (length - 4) - seat - (parts.BLOCK_TOP_MM - SERVO_FACE_MM) < 0  # the servo's own ones, 6 mm, would not reach
    tip = parts.SADDLE_HALF_MM + parts.BRACKET_GAP_MM + parts.BRACKET_UPRIGHT_MM - SIDEWAYS
    assert tip > parts.BRACKET_PILOT_TO_MM + 0.5 and parts.SADDLE_HALF_MM - tip > 4.5


def test_a_driver_reaches_every_screw(brackets, mount):
    """A shank of 3 mm. The mount's holder stands over the two inner screws, so there it leans outward, and the bore lets it."""
    for side, sign in zip(SIDES, (1, -1)):
        around = [brackets[side], mount]
        for x, y in parts.BRACKET_SERVO_SCREWS_MM:
            seat, lean = (parts.BRACKET_SEAT_MM, 10) if y == parts.HIP_SERVO_HOLES_MM[1][0] else (parts.BRACKET_BASE_MM, 0)
            start = np.array([x, sign * y, parts.BLOCK_TOP_MM + seat + 1.4])  # in the cross of a head 1.4 mm high
            way = np.array([0, sign * np.sin(np.radians(lean)), np.cos(np.radians(lean))])
            line = start + np.linspace(0, 90, 300)[:, None] * way
            off = min(trimesh.proximity.closest_point(mesh, line)[1].min() for mesh in around)
            assert off > 1.5, (side, x, y, round(float(off), 2))
        for x, z in parts.BRACKET_SCREWS_MM:
            line = np.array([x, 0, z]) + np.linspace(parts.SADDLE_HALF_MM + parts.BRACKET_UPRIGHT_MM + 1.6, 90, 200)[:, None] * [0, sign, 0]
            assert trimesh.proximity.closest_point(brackets[side], line)[1].min() > 1.5


def box(xs, ys, zs):
    solid = trimesh.creation.box(bounds=np.array([xs, ys, zs]).T)
    return solid.subdivide().subdivide().subdivide()


def test_the_hip_yaw_servos_plugs_and_their_way_out_stay_free(brackets, mount):
    """The plugs stand up through a slot of the plate, in each bracket's gap, and their cables go forward between its low arm and the roof."""
    import stock

    (x0, x1), (y0, y1), top = parts.HIP_SERVO_PLUGS_MM
    low, high = np.min([c[0] for c in stock.SERVO_CONNECTORS], axis=0), np.max([c[1] for c in stock.SERVO_CONNECTORS], axis=0)
    servo = np.array([(study.CASE_MM[0][0] + study.CASE_MM[0][1]) / 2, (study.CASE_MM[1][0] + study.CASE_MM[1][1]) / 2])  # its horn points down
    assert np.allclose((x0, x1), servo[0] + [low[0], high[0]], atol=0.3) and np.allclose((y0, y1), servo[1] + [low[1], high[1]], atol=0.3)
    for side, sign in zip(SIDES, (1, -1)):
        ys = sorted((sign * y0, sign * y1))
        assert gap(box((x0, x1), ys, (parts.BLOCK_TOP_MM, top)), [brackets[side], mount]) > 0.95, side
        ys = sorted((sign * 29.0, sign * 40.0))  # the roof comes down to the plate farther out
        over = parts.BLOCK_TOP_MM + parts.BRACKET_ARM_MM[1] + 0.5
        assert gap(box((x1, -5.0), ys, (over, over + 6.0)), [brackets[side], mount, study.duck_part("trunk_top"), study.duck_part("body_middle_top")]) > 0.4, side


def test_the_arms_lead_passes_clear(brackets):
    text = (HOLLOW.parent / "spikes/mount_access/route.txt").read_text(encoding="utf-8")
    corners = np.array([[float(v) for v in row] for row in re.findall(r"^ +\( *([-\d.]+), *([-\d.]+), *([-\d.]+)\)$", text, re.M)])
    lead = np.vstack([np.linspace(a, b, 60) for a, b in zip(corners, corners[1:])])
    assert min(trimesh.proximity.closest_point(b, lead)[1].min() for b in brackets.values()) > 30


def test_the_record_is_of_these_parts(record):
    assert record.splitlines()[1] == study.shape_judged(), "run python hollow/trunk_brackets.py with the walks (they are not in this repository)"


def table(record, title):
    lines = record[record.index(title):].splitlines()
    rows = [[cell.strip() for cell in line.strip("|").split("|")] for line in lines if line.startswith("|")]
    end = next((k for k, row in enumerate(rows[2:], 2) if row[0] in ("Contacts", "Robot")), len(rows))
    return rows[2:end]


def test_the_page_gives_the_records_figures(page, record):
    for robot, held, plate, _, farther, _, bracket, foot, *_ in table(record, "Walking at full stick"):
        if "cracked" in held:
            continue
        first = lambda cell: cell.split(",")[0]  # noqa: E731
        assert f"| {robot} | {held} | {first(plate)} | {first(farther)} | {first(bracket)} | {first(foot)} |" in page, (robot, held)
    for contact, part, falls, under, lowest, *_ in table(record, "Falls all round"):
        assert f"| {contact} | {part} | {falls} | {under} | {lowest} |" in page, (contact, part)


def test_a_screwed_joint_passes_on_no_pull():
    """Under a servo screw's head a pull across the plate's layers counts for nothing, and all else for what it is. Away from it every pull counts."""
    turn = study.UP["z"]
    at = np.array([[-51.75 + 3.3, 24.8, 85.0], [-51.75 + 3.3, -24.8, 85.0], [-51.75, 34.0, 85.0], [15.0, 16.0, 55.0]])  # two beside screws, two not
    pull, shear, along = np.eye(6)[1], np.eye(6)[3], np.eye(6)[0]
    units = dict(stress=np.repeat(np.stack([pull, shear, along], axis=1)[None], 4, axis=0).astype(np.float32), centres=at @ turn.T, skin=np.ones(4), leave=np.zeros(4, bool), h=0.75)
    away, pressed = study.judges_of_trunk(units)
    assert set(away.judged) == {2, 3} and set(pressed.judged) == {0, 1}
    loads = 5 * np.array([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, 0, 1]])
    glued, screwed = (np.maximum(*judge.use(units["stress"], loads))[:, 0] for judge in (away, pressed))
    assert glued[0] == pytest.approx(5 / study.strength.YIELD_Z_MPA) and screwed[0] == 0  # pulled apart
    assert screwed[1] == pytest.approx(5 / study.strength.YIELD_XY_MPA)  # pressed: as solid plastic, which does not part
    assert screwed[2:] == pytest.approx(glued[2:]) and (screwed[2:] > 0).all()  # sheared, and pulled along the layers


def test_the_study_uses_the_places_of_the_drawing():
    assert len(study.SCREWS) == study.NECK_SCREWS + 2 * len(parts.BRACKET_SCREWS_MM) == 8
    assert study.SERVO_TOP_MM == pytest.approx(SERVO_FACE_MM, abs=0.05)
    assert {seat for _, _, seat in study.servo_screws()} == {parts.BLOCK_TOP_MM + parts.BRACKET_SEAT_MM, parts.BLOCK_TOP_MM + parts.BRACKET_BASE_MM}
    assert all(profile["infill"] == 1.0 for profile in params.BRACKET_PROFILE.values())
