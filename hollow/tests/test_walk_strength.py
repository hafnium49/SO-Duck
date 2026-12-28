"""The mount's loads from walking and what they do to it (walk_strength.py, spikes/walking/mount_loads.py)."""

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hollow"), str(ROOT / "hollow/cad"), str(ROOT / "spikes/walking"), str(ROOT / "spikes/falls")]

import fine_strength as fine  # noqa: E402
import strength  # noqa: E402
import walk_strength as w  # noqa: E402

PULL = np.zeros((1, 6, 6), np.float32)
PULL[0, 0, 0] = 1.0                              # 1 MPa along the layers for 1 N


def held(newtons, steps=1):
    return np.tile(np.float32([newtons, 0, 0, 0, 0, 0]), (steps * w.STEP, 1))


def test_the_curves_are_what_ezeh_and_susmel_give():
    assert w.wear(held(4.26), PULL, "design")[0] == pytest.approx(1 / 2e6, rel=1e-5)       # it never changes: the largest stress counts, not the swing
    assert w.wear(held(6.7), PULL, "half")[0] == pytest.approx(1 / 2e6, rel=1e-5)
    assert w.wear(held(8.52, 3), PULL, "design")[0] == pytest.approx(3 * 2**5.5 / 2e6, rel=1e-5)
    across = np.zeros((1, 6, 6), np.float32)
    across[0, 1, 0] = 1.0                        # the same pull across the layers does more, by the ratio of the strengths
    assert w.wear(held(4.26), across, "design")[0] == pytest.approx((50.8 / 27) ** 5.5 / 2e6, rel=1e-5)


def test_one_hard_step_among_many_counts_once():
    rows = np.vstack([held(1), held(20), held(1)])
    rows[: w.STEP // 2] *= -1                    # either sign, and only the largest of a step
    assert w.wear(rows, PULL, "design")[0] == pytest.approx((2 * (1 / 4.26) ** 5.5 + (20 / 4.26) ** 5.5) / 2e6, rel=1e-5)
    assert len(w.whole_steps(np.zeros((3 * w.STEP + 20, 6)))) == 3 * w.STEP


def bar(h, hot=1.0):
    """A solid bar pulled along, with one cube in its middle that reads `hot` times the stress, as beside a corner."""
    centres = (np.indices((round(12 / h), round(6 / h), round(6 / h))).reshape(3, -1).T + 0.5) * h
    stress = np.zeros((len(centres), 6, 6), np.float32)
    stress[:, 0, 0] = 1.0
    stress[np.argmin(np.linalg.norm(centres - [6, 3, 3], axis=1)), 0, 0] = hot
    return fine.Judge(stress, centres, np.ones(len(centres)), h)


def test_the_hours_of_a_bar_and_of_one_hot_cube_in_it():
    stress = 12.0
    steps = 2e6 * (4.26 / stress) ** 5.5

    def hours_of(judge):
        walks = [held(stress, 20)]
        return w.hours(walks, *w.places(judge, walks), "design")
    hours, _ = hours_of(bar(0.5))
    assert hours == pytest.approx(steps * w.STEP * w.ROW_S / 3600, rel=0.02)
    single = hours / 4**5.5
    hot, place = hours_of(bar(0.5, 4.0))
    assert 5 * single < hot < hours and np.linalg.norm(place - [6, 3, 3]) < 1.5             # the average is over far more plastic than a cube


def test_the_load_on_the_mount_is_what_changes_the_arms_momentum():
    """mount_loads.wrench against weight and the change of the momentum of everything on the mount, in a push of spikes/falls."""
    mujoco = pytest.importorskip("mujoco")
    import falls
    import mount_loads

    assert 1000 * mount_loads.SEAT_M == pytest.approx(fine.SEAT_CENTRE_MM)
    m = falls.load()
    d = mujoco.MjData(m)
    servos = falls.Servos(m, falls.torque_limits())
    legs, arm = falls.stances()["walking"]
    servos.target = dict(legs) | {"gripper": 0.0} | dict(arm)
    for n, q in servos.target.items():
        d.qpos[servos.qadr[n]] = q
    falls.place_flat(m, d)
    mount, trunk = m.body("upper_mount").id, m.body("trunk_assembly").id
    kg, weight = m.body_subtreemass[mount], m.body_subtreemass[mount] * m.opt.gravity
    d.qvel[:6] = [0.3, -0.2, 0.1, 1.0, -2.0, 0.5]
    largest = 0.0
    for _ in range(60):
        servos.apply(d)
        mujoco.mj_forward(m, d)
        turn = d.xmat[trunk].reshape(3, 3).copy()
        seat = d.xpos[trunk] + turn @ mount_loads.SEAT_M

        def momentum():
            mujoco.mj_subtreeVel(m, d)
            linear = kg * d.subtree_linvel[mount]
            return linear.copy(), d.subtree_angmom[mount] + np.cross(d.subtree_com[mount] - seat, linear)
        told = mount_loads.wrench(m, d, mount, trunk)
        (p0, l0), com = momentum(), d.subtree_com[mount].copy()
        mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d)
        p1, l1 = momentum()
        force, moment = (p1 - p0) / m.opt.timestep - weight, (l1 - l0) / m.opt.timestep - np.cross(com - seat, weight)
        found = np.r_[turn.T @ force, turn.T @ moment]
        largest = max(largest, np.abs(told[:3]).max())
        assert told == pytest.approx(found, abs=0.05 + 0.03 * np.abs(told).max())
    assert largest > 1.5 * kg * 9.81             # it was shaken, not just held


def rows(name):
    """{first cell: the other cells} of a table in one of the two outputs."""
    lines = (ROOT / "hollow" / name).read_text(encoding="utf-8").splitlines()
    cells = [[c.strip() for c in line.strip("|").split("|")] for line in lines if line.startswith("| ") and "---" not in line]
    return {c[0] if c[0] not in ("default", "stiffer") else tuple(c[:2]): c[1:] for c in cells}


def test_the_strength_page_has_the_figures_of_the_output():
    page = (ROOT / "hollow/STRENGTH.md").read_text(encoding="utf-8")
    lives = rows("walk_strength.txt")
    table = page[page.index("| Simulated robot | Hours, ten pairs"):].split("\n\n")[0].splitlines()[2:]
    for robot, line in zip(("nominal", "the mount gives way", "all together 3"), table, strict=True):
        assert line.strip("| ").split("|")[-1].strip() == lives[robot][0].split(" / ")[1], robot
    assert " hours, ".join((lives["nominal"][1].split(" / ")[1], "")) + f"{lives['the mount gives way'][1].split(' / ')[1]} and {lives['all together 3'][1].split(' / ')[1]} in the last column" in page
    soft, hard = (lives["default", "a leg's servo goes silent in a walk"], lives["stiffer", "a leg's servo goes silent in a walk"])
    many = sum(int(cells[1]) for key, cells in lives.items() if key[0] == "stiffer" and "in a walk" in key[1])
    assert f"{many} of them stay at {soft[2]} or more, against {lives['default', 'from standing, pushed over'][2]} for" in page
    assert f"{hard[-1]} of {many} go under 1, the lowest {hard[2]}, against {lives['stiffer', 'from standing, pushed over'][2]} from standing" in page
    foot = rows("walk_foot.txt")
    table = page[page.index("| Simulated robot | The foot's plastic"):].split("\n\n")[0].splitlines()[2:]
    for robot, line in zip(("nominal", "the mount gives way", "all together 3"), table, strict=True):
        plastic, _, _, shear, _, hole, half = foot[robot]
        assert [c.strip() for c in line.strip("|").split("|")[1:]] == [plastic, hole, half, f"{shear} N"], robot


def test_the_variants_table_is_the_output():
    page = (ROOT / "hollow/STRENGTH.md").read_text(encoding="utf-8")
    fine_ = {name: [cell.split(" / ")[1] for cell in cells[:2]] + [cells[-1]] for name, cells in rows("walk_variants.txt").items() if name != "Robot"}
    table = page[page.index("| What is changed |"):].split("\n\n")[0].splitlines()[2:]
    told = sorted([c.strip() for c in line.strip("|").split("|")][1:] for line in table)
    assert told == sorted([f"{sunk} mm", design, half] for name, (design, half, sunk) in fine_.items() if "parked" not in name and "with steps" not in name)
    assert f"in about {float(fine_['all together 3 and the arm parked'][0]) * 60:.0f} minutes" in page
    now = {name: cells[0].split(" / ")[1] for name, cells in rows("walk_strength.txt").items() if isinstance(name, str) and " / " in cells[0]}
    for line in page[page.index("| Simulated robot | Upstream's steps |"):].split("\n\n")[0].splitlines()[2:]:
        name, *hours = [c.strip() for c in line.strip("|").split("|")]
        name = name[0].lower() + name[1:]
        steps = f"{'as designed' if 'mount' in name else name} with steps"
        assert hours == [fine_[f"{steps} 1.0 times as quick"][0], now[name], fine_[f"{steps} 1.2 times as quick"][0]], name


def test_a_hole_wears_by_the_same_curve():
    allowance = w.strength.NECK_SHEAR_N                      # half the strength of the plastic behind it
    share = 0.5 * w.strength.YIELD_XY_MPA / 4.26
    assert w.holes_wear(np.array([[allowance, 0.0]] * 3), "design") == pytest.approx([3 * share**5.5 / 2e6, 0.0])
