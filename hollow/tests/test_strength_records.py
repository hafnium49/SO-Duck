"""The figures the documents give for the printed parts are the ones in the committed outputs."""
import re

import numpy as np
import pytest

import params
import saddle_loads as saddle
import strength

FALL = "falls, default contacts"
STIFF = "falls, stiffer contacts"


@pytest.fixture(scope="module")
def text(root):
    return lambda name: re.sub(r"\s+", " ", (root / name).read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def table(root):
    """The rows of one of strength.py's outputs, by load: (along the layers, across them)."""
    def read(name):
        rows = re.findall(r"^\| ([^|]+) \| [^|]+ \| [^|]+ \| ([\d.]+) \| ([\d.]+) \| \[", (root / "hollow" / name).read_text(encoding="utf-8"), re.M)
        assert len(rows) == (5 if name == "strength.txt" else 7), name  # run without --carry: no falls from the walking posture
        return {load: (float(along), float(across)) for load, along, across in rows}
    return read


def test_the_falls_factors_in_the_documents_are_the_outputs(text, table):
    walls, layers, coarse = table("strength_075.txt"), table("strength_layers.txt"), table("strength.txt")
    for load, row in walls.items():
        assert f"| {row[0]:.2f} | {row[1]:.2f} | {layers[load][1]:.2f} |" in text("hollow/STRENGTH.md"), load
    fall, cautious = walls[FALL][1], layers[FALL][1]
    assert f"its factor across the layers is {fall:.2f}, and {cautious:.2f} in the more cautious model" in text("hollow/STRENGTH.md")
    assert f"it is {coarse[FALL][1]:.2f} on 1 mm cubes and {fall:.2f} on 0.75 mm cubes" in text("hollow/STRENGTH.md")
    assert f"(factor {cautious:.2f} to {fall:.2f}, and still falling as the mesh gets finer)" in text("hollow/README.md")
    assert f"it can crack ({layers[STIFF][1]:.2f} to {walls[STIFF][1]:.2f})" in text("hollow/README.md")
    assert f"With the stiffer contacts the factor is {walls[STIFF][1]:.2f}, or {layers[STIFF][1]:.2f} in the cautious model" in text("hollow/STRENGTH.md")
    assert f"In a stalled push it is {walls['gravity + stalled push at the tool'][1]:.2f}." in text("hollow/STRENGTH.md")
    assert f"is {fall:.2f}, or {cautious:.2f} in the cautious model, against 1.0." in text("HANDOFF.md")
    assert f"In stiffer falls it is {layers[STIFF][1]:.2f} to {walls[STIFF][1]:.2f}." in text("HANDOFF.md")


def test_the_plan_and_the_roadmap_do_not_call_the_mount_safe_in_a_fall(text, table):
    """About 1 on a mesh that still lowers it is no pass, and the saddle's edges are below 1."""
    for name in ("hollow/STRENGTH.md", "hollow/README.md"):
        assert "just meets the target" not in text(name) and "still fall" in text(name), name
    fall, cautious = table("strength_075.txt")[FALL][1], table("strength_layers.txt")[FALL][1]
    for name in ("BUILD_PLAN.md", "ROADMAP.md"):
        assert f"factor is about 1 ({fall:.2f} and {cautious:.2f}), and still falls as the mesh gets finer" in text(name), name
        assert "pass the default falls" not in text(name) and "They pass their checks in simulation" not in text(name), name


def test_what_leaving_out_the_slivers_of_wall_does_is_on_record(root, text, table):
    """The cautious factor depends on which cubes are read, so each choice has its output."""
    read = {limit: table(name) for limit, name in ((0.0, "strength_layers_all.txt"), (strength.SLIVER, "strength_layers.txt"), (1 / 3, "strength_layers_third.txt"))}
    kept, stiff = ({limit: rows[load][1] for limit, rows in read.items()} for load in (FALL, STIFF))
    assert kept[0.0] < kept[strength.SLIVER] < kept[1 / 3]
    assert "In the stiffer falls the three choices give {:.2f}, {:.2f} and {:.2f}.".format(*stiff.values()) in text("hollow/STRENGTH.md")
    for limit, name in ((0.0, "strength_layers_all.txt"), (1 / 3, "strength_layers_third.txt")):
        assert f"[{kept[limit]:.2f}]({name})" in text("hollow/STRENGTH.md"), name


def saddle_rows(root):
    rows = []
    for line in (root / "hollow" / "saddle_loads.txt").read_text(encoding="utf-8").splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 13 and cells[1] in saddle.GAPS_MM:
            rows.append(dict(model=cells[0], gaps=cells[1], contacts=cells[2], falls=cells[3], stretch=float(cells[4]), hook=float(cells[5]), across=float(cells[9]), away=float(cells[11])))
    assert len(rows) >= 32
    return rows


def test_the_saddles_edges_and_the_screw_holes_are_as_the_output_says(root, text):
    rows = saddle_rows(root)
    def one(**want):
        return next(r for r in rows if all(r[k] == v for k, v in want.items()))
    usual = dict(contacts="default", falls="parked or reaching")
    coarse, fine = (one(model=f"layers apart, {h} mm", gaps="as drawn", **usual) for h in ("1", "0.75"))
    wide = one(model="layers apart, 0.75 mm", gaps="wide", **usual)
    study = text("hollow/SOCKET_LOADS.md")
    assert f"is {coarse['across']:.2f} on 1 mm cubes and {fine['across']:.2f} on 0.75 mm cubes, under a rib of the hook" in study
    assert f"Away from the ribs it is {coarse['away']:.2f} and {fine['away']:.2f}" in study
    assert f"{wide['away']:.2f} with gaps 0.15 mm wider" in study
    assert f"up to {coarse['stretch']:.2f} mm in the default falls" in study
    assert f"the lower part reads {coarse['away']:.2f} on 1 mm cubes and {fine['away']:.2f} on 0.75 mm cubes" in text("hollow/STRENGTH.md")
    assert f"only if their holes give by up to {coarse['stretch']:.2f} mm, and the edges of the saddle's hook can yield ({fine['across']:.2f} under a rib)" in text("BUILD_PLAN.md")
    shares = re.search(r"^\| default \| parked or reaching \| \d+ \| ([\d.]+) \| ([\d.]+) \| ([\d.]+) \|$", (root / "hollow" / "saddle_loads.txt").read_text(encoding="utf-8"), re.M)
    assert f"holds the neck screws at {max(shares[2], shares[3])} of their allowance only if their holes give by up to {coarse['stretch']:.2f} mm" in text("HANDOFF.md")


def test_the_hooks_own_bending_is_worked_out(root, text):
    """A cantilever: the pull at the middle of the face it bears on, and at worst at that face's lower end."""
    pull = next(r["hook"] for r in saddle_rows(root) if r["model"] == "layers apart, 0.75 mm" and r["gaps"] == "as drawn" and r["contacts"] == "default" and r["falls"] == "parked or reaching")
    middle, end = saddle.hook_bending_mpa(pull)
    assert middle < end < strength.YIELD_XY_MPA / 3
    assert f"{pull:.0f} N on it bends its {saddle.parts.HOOK_MM} mm root with {middle:.0f} MPa along the layers if it pulls at the middle of the face, and {end:.0f} MPa if it all pulls at the lower end" in text("hollow/SOCKET_LOADS.md")


def test_the_support_margins_are_the_outputs(root, text):
    output = (root / "hollow" / "print_variation_project.txt").read_text(encoding="utf-8")
    cases = dict(re.findall(r"Independent \+/- ([\d.]+) g, \d+ cases\n(.*?)\n  (?=PASS|FAIL)", output, re.S))
    least = {grams: min(float(v) for v in re.findall(r"(?:target|stored|grid) mm: ([\d.]+)", body)) for grams, body in cases.items()}
    reserve = {grams: min(float(v) for v in re.findall(r"(?:empty|loaded) reserve mN m: (-?[\d.]+)", body)) for grams, body in cases.items()}
    assert min(least.values()) >= 5
    assert reserve["0.5"] >= 0 > reserve["1"]  # why each part has to come out within half a gram: the shoulder's torque, not the support
    assert f"the same parts keep at least {least['0']:.2f} mm at the 85 targets" in text("hollow/PRINT_REPLAY.md")
    assert f"the least support is {least['0.5']:.2f} mm. At 1 g the support still passes, {least['1']:.2f} mm" in text("hollow/PRINT_REPLAY.md")
    assert f"[{least['0.5']:.2f} mm](hollow/print_variation_project.txt)" in text("HANDOFF.md")
    assert f"At ±1 g the support holds at {least['1']:.2f} mm, but target 65 asks {-reserve['1']:.1f} mN·m more" in text("HANDOFF.md")


def test_the_forearms_movement_is_the_output(root, text):
    row = next(line for line in (root / "hollow" / "path_stiffness.txt").read_text(encoding="utf-8").splitlines() if line.startswith("| elbow_to_forearm_roll | perimeters and end layers apart |"))
    tool = float(row.split("|")[4])
    assert f"the tool moves {tool:.2f} mm under the carried weight" in text("hollow/LINK_STIFFNESS.md")
    assert f"gives {tool:.2f} mm of tool movement against 0.71 mm" in text("HANDOFF.md")


def test_the_strength_solver_is_run_far_enough():
    """strength.py stops at a residual of 1e-7 where the stiffness study goes to 1e-9: the stresses are the same."""
    settings = params.part_wall_mm("neck_socket_mount"), params.part_infill("neck_socket_mount")
    loose, tight = (strength.unit_cases(2.0, *settings, tol=tol)[0] for tol in (1e-7, 1e-9))  # the stresses
    assert np.abs(loose - tight).max() < 1e-4 * np.abs(tight).max()
