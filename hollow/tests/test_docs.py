import re

import cadquery as cq
import numpy as np
import pytest

import assemble
import build_parts
import horn_check
import loads
import params
import postures

JOINTS7 = ["shoulder yaw", "shoulder pitch", "elbow", "forearm roll", "wrist flex", "wrist roll", "gripper"]
PARTS = ("neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist")
# The heavier print setting the guides warn about: three walls of 0.45 mm, 20 % infill, for all three parts.
HEAVIER_PRINT = {"PRINT_WALL_MM": 1.35, "PRINT_INFILL": 0.20}
# The orientation that BUILD.md recommends for each part.
ORIENTATION = {"neck_socket_mount": "+y", "elbow_to_forearm_roll": "+y", "forearm_roll_to_wrist": "+x"}


@pytest.fixture(scope="module")
def build(root):
    return (root / "hollow" / "BUILD.md").read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def readme(root):
    return (root / "hollow" / "README.md").read_text(encoding="utf-8")


def test_build_guide_covers_every_joint_and_part(build):
    text = build.lower()
    assert all(text.count(joint) >= 2 for joint in JOINTS7)  # once in the servo list, once in horn indexing
    assert all(name in text for name in PARTS)
    assert "14.4" in text and "not yet printed" in text


def test_build_guide_masses_are_as_printed(build, readme):
    for name in PARTS:
        solid = cq.importers.importStep(str(build_parts.OUT / f"{name}.step")).val()
        grams = f"{params.part_grams(name, solid):.1f} g"
        assert re.search(rf"`{name}` \| {re.escape(grams)} \|", build), (name, grams)
        assert grams in readme, (name, grams)


def test_build_guide_tooth_checks_are_computed(build, robot):
    for label, _, distance in horn_check.table(robot):
        rows = [line for line in build.splitlines() if line.lower().startswith(f"| {label} |") and line.endswith(" mm |")]
        assert len(rows) == 1 and rows[0].endswith(f"| {distance:.0f} mm |"), (label, distance)
    origins, tool = horn_check.zero_pose(robot)
    assert f"the elbow {origins['forearm_pitch'][2]:.0f} mm above" in build
    assert f"the tool point {-tool[0]:.0f} mm behind the trunk's origin and {tool[2]:.0f} mm above it" in build


def test_build_guide_measures_from_features_a_builder_can_find(robot, build):
    """The pad and the trunk's origin are placed from the shoulder yaw axis and the roof."""
    import mujoco

    m = robot.model
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    trunk = m.body("trunk_assembly").id
    rotation, origin = d.xmat[trunk].reshape(3, 3), d.xpos[trunk]
    yaw = m.joint("shoulder_yaw").id
    assert np.allclose(d.xaxis[yaw] @ rotation, [0, 0, 1])
    axis = 1000 * (d.xanchor[yaw] - origin) @ rotation
    pad = 1000 * (d.xpos[m.body("park_pad").id] - origin) @ rotation  # the pad's base, on the roof
    assert f"its centre {axis[0] - pad[0]:.0f} mm behind the shoulder yaw axis and {pad[1] - axis[1]:.0f} mm to the left of it" in build
    assert f"lies on the shoulder yaw axis, within {np.hypot(*axis[:2]):.0f} mm, and {pad[2]:.0f} mm below the flat top of the roof" in build


def test_build_guide_orientations_are_computed(build):
    for name, up in ORIENTATION.items():
        overhang, bed, height = build_parts.orientations(name)[up]
        row = next(line for line in build.splitlines() if line.startswith(f"| `{name}` | {up} up"))
        assert f"{height:.0f} mm tall" in row and f"{overhang:.1f} cm² of overhang" in row, (name, row)


def test_readme_figures_match_the_programs(readme, robot):
    q, _ = postures.read_targets()
    reached = 96 - len(postures.UNREACHED)
    covered = reached - len(postures.OVER_LIMIT)
    assert f"**{covered} of the 96 targets are reached within the load limit.**" in readme
    assert f"| {reached}/96 |" in readme and f"| {covered}/96 |" in readme
    empty, loaded = loads.stock_baseline()
    assert f"**{empty:.3f} N m empty and {loaded:.3f} N m with 100 g**" in readme
    rows = np.delete(q, list(postures.UNREACHED) + list(postures.OVER_LIMIT), axis=0)
    worst = postures.shoulder_torque(robot, rows).max(), postures.shoulder_torque(robot, rows, params.PAYLOAD_KG).max()
    assert f"The worst of the {covered} asks {worst[0]:.3f} N m empty and {worst[1]:.3f} N m with 100 g." in readme
    for target in postures.OVER_LIMIT:
        a = postures.shoulder_torque(robot, q[target])[0]
        b = postures.shoulder_torque(robot, q[target], params.PAYLOAD_KG)[0]
        assert f"| {target} | {a:.3f} N m | {b:.3f} N m |" in readme, target
    assert f"**{postures.overhead_height_mm(robot):.0f} mm** above the floor" in readme
    assert f"{len(postures.fold_path())} frames lead from overhead to parked" in readme
    none = ", ".join(str(t) for t in postures.UNREACHED[:-1]) + f" and {postures.UNREACHED[-1]}"
    over = ", ".join(str(t) for t in postures.OVER_LIMIT[:-1]) + f" and {postures.OVER_LIMIT[-1]}"
    assert f"exactly targets {none} fail and exactly targets {over} are over the load limit" in readme


def test_readme_ranges_are_the_model_ranges(readme):
    low, high = params.RANGES_DEG["shoulder_pitch"]
    assert f"shoulder pitch −{-low:.0f}° to {high:.0f}°" in readme
    low, high = params.RANGES_DEG["wrist_roll"]
    assert f"wrist roll −{-low:.0f}° to {high:.0f}°" in readme
    for joint, label in (("shoulder_yaw", "Shoulder yaw"), ("forearm_pitch", "elbow"), ("forearm_roll", "forearm roll"), ("wrist_flex", "wrist flex")):
        assert f"{label} ±{params.RANGES_DEG[joint][1]:.0f}°" in readme, joint


def test_no_readiness_claim(root, build, readme):
    top = (root / "README.md").read_text(encoding="utf-8")
    for text in (build, readme, top):
        assert "ready to print" not in text.lower() and "ready to build" not in text.lower()
    assert "not yet printed" in readme.lower() and "not yet printed" in top.lower()
    assert set(assemble.CUSTOM.values()) == set(PARTS)


def test_guides_state_what_a_heavier_print_costs(robot, build, readme, monkeypatch):
    """The stored postures replayed with the three parts weighed at the heavier print setting."""
    import mujoco

    import model
    import resolve

    solids = {geom: cq.importers.importStep(str(build_parts.OUT / f"{assemble.CUSTOM[geom]}.step")).val() for geom in build_parts.CUSTOM}
    carriers = {body for _, body, _ in build_parts.CUSTOM.values()}
    q, _ = postures.read_targets()
    positions, rotations, _ = postures.target_frames()
    covered = 96 - len(postures.UNREACHED) - len(postures.OVER_LIMIT)
    m = robot.model
    mass, centre = m.body_mass.copy(), m.body_ipos.copy()
    for name, value in HEAVIER_PRINT.items():
        monkeypatch.setattr(params, name, value)
    monkeypatch.setattr(params, "PRINT_FACTOR", {})  # all three parts at that setting by the bare rule: a slicer lays down more
    try:
        for body, (kg, at) in build_parts.masses(solids).items():
            if body in carriers:
                m.body_mass[m.body(body).id], m.body_ipos[m.body(body).id] = kg, at
        mujoco.mj_setConst(m, robot.data)
        extra = round(1000 * (m.body_mass.sum() - mass.sum()))
        ok, _ = resolve.passes(robot, model.tested_pairs(robot), q, np.arange(96), positions, rotations)
        kept = int((ok & postures.within_limit(robot, q)).sum())
        lost = sorted(set(np.flatnonzero(~ok).tolist()) - set(postures.UNREACHED))
    finally:  # the model is shared by the whole session
        m.body_mass[:], m.body_ipos[:] = mass, centre
        mujoco.mj_setConst(m, robot.data)
    assert lost == [34, 54, 90] and kept < covered
    claim = (
        f"with three walls (1.35 mm) and 20 % infill the robot is {extra} g heavier, the stored postures keep {kept} "
        f"targets within the limit instead of {covered}, and targets 34, 54 and 90 lose their 5 mm support margin"
    )
    assert claim in build, claim
    assert claim[0].upper() + claim[1:] in readme, claim


def test_readme_stiffness_table_is_the_csv(readme):
    import stiffness

    rows = stiffness.read()
    for row in rows:
        name = " with ".join(f"`{part}`" for part in row["part"].split(" with ")) + (", stock" if row["kind"] == "stock" else "")
        tool = f" {row['tool_mm']} mm |" if row["tool_mm"] else " |"
        assert f"| {name} | {row['grams']} g | {row['deg_per_Nm_worst']}° |{tool}" in readme, row["part"]
    stock = max(float(row["deg_per_Nm_worst"]) for row in rows if row["kind"] == "stock")
    printed = [float(row["deg_per_Nm_worst"]) / stock for row in rows if row["kind"] == "printed"]
    assert f"turn {min(printed):.1f} to {max(printed):.1f} times as far as the seat of the most flexible stock link" in readme


def test_guides_state_how_much_weight_the_count_tolerates(robot, build, readme, passing_q):
    grams = postures.tolerated_grams(robot, passing_q).min()
    claim = f"about {grams:.0f} g more"
    assert claim in readme, claim
    # Extra plastic in one link costs the count more than the same spread over the three parts,
    # so the guides give the worst split: all of it in the more sensitive link.
    alone = {part: postures.tolerated_grams(robot, passing_q, (part,)).min() for part in postures.PARTS_ALONE}
    links = min(alone[part] for part in postures.LINKS)
    assert links < grams and alone["shoulder_mount"] > grams
    for claim in (f"the two links together weigh about {links:.0f} g more", f"the mount about {alone['shoulder_mount']:.0f} g more"):
        assert claim in build and claim in readme, claim
    claim = f"{alone['wrist_flex_link']:.0f} g more in the wrist link alone"
    assert claim in build and claim in readme, claim
    assert f"{alone['forearm_roll_link']:.0f} g more in the forearm link alone" in readme
    total = sum(params.part_grams(assemble.CUSTOM[geom], s) for geom, s in postures._part_solids().items())
    assert f"{total:.0f} g" in readme and f"{total:.0f} g" in build
    # The targets the guides name, and the limit each one loses.
    wrist, forearm, mount = (first_lost(robot, passing_q, (part,)) for part in ("wrist_flex_link", "forearm_roll_link", "shoulder_mount"))
    def loses(lost):
        return f"costs target {lost[1]} its support margin" if lost[2] == "support margin" else f"takes target {lost[1]} out of the load limit"

    assert mount[2] == "support margin"
    assert f"in the wrist link alone {loses(wrist)}" in readme
    assert f"in the wrist link alone already {loses(wrist)}" in build
    assert f"in the forearm link alone {loses(forearm)}" in readme
    assert f"target {mount[1]} loses its margin first" in readme
    first, second = first_lost(robot, passing_q), first_lost(robot, passing_q, rank=1)
    assert first[2] == "load limit" and second[2] == "support margin"
    assert f"about {first[0]:.0f} g more than the {total:.0f} g the model gives them: target {first[1]} then leaves the load limit, "            f"and at about {second[0]:.0f} g target {second[1]} loses its support margin" in readme


def first_lost(robot, q, parts=None, rank=0):
    """(grams, target, limit) of the covered target that is lost first, or rank-th, as the printed parts get heavier."""
    import numpy as np

    by_load, by_margin = postures.tolerance_by_limit(robot, q, parts)
    grams = np.minimum(by_load, by_margin)
    k = int(np.argsort(grams, kind="stable")[rank])
    covered = [t for t in range(len(postures.read_targets()[0])) if t not in postures.UNREACHED + postures.OVER_LIMIT]
    return float(grams[k]), covered[k], "load limit" if by_load[k] <= by_margin[k] else "support margin"
