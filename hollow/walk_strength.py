"""The neck mount under the loads of walking and of falling while walking: the record is STRENGTH.md, the figures walk_strength.txt.

    python spikes/walking/mount_loads.py <Open_Duck_Playground> <policy.onnx> --limits 0.12,0.15,0.8 --out loads.npz
    python hollow/walk_strength.py loads.npz            # about a quarter of an hour

mount_loads.py keeps the force and the moment that the trunk puts into the mount. Here they go into the mesh and the unit loads of fine_strength.py, on
its cautious model of the print.

Falls are judged one by one as fine_strength.py judges its own, beside the falls of strength.py from standing on the same mesh.

Walking is judged by the hours of it that use up the plastic's fatigue life, after Ezeh and Susmel's tests of printed PLA:

- Plain samples (Int. J. Fatigue 126 (2019) 319). The life goes by the largest stress of a cycle, which takes the mean load in. Nine samples in ten
  or more outlast the design curve: 0.1 of the tensile strength at two million cycles, with an inverse slope of 5.5. Half outlast 6.7 MPa with 5.1 (in their next paper).
- Notched samples (Int. J. Fatigue 136 (2020) 105583, accepted manuscript eprints.whiterose.ac.uk/158161). A notch lasts as long as a plain sample under the stress
  averaged round it, over a length that falls with the life: L = 16.4 N^-0.242 mm for N cycles, or 1.8 mm at ten thousand and 0.5 mm at two million. They pulled
  along the layers. Across them, where the mount tires, no test of a notch was found, and in a single pull the length is shorter there (fine_strength.py). So the
  ball of fine_strength.py is used, 0.45 mm in radius, which is what their law gives at a million cycles. Their longer lengths would give two to four times these hours.
  A single cube's stress has no limit beside a corner: with it, the hours fell fivefold from cubes of 1 mm to those of 0.75 mm.

Each step of a foot counts as one cycle, by the largest stress in it, and the steps' shares of the life are added up (Miner) at each place. Counting every swing (rainflow)
by its largest stress gives 0.8 to 1.0 of the wear. Across
the layers the strength is scaled by the data sheet's ratio, as strength.py does. Most lives here are decided across them. Plain samples pulled across them in
Ljubljana (Int. J. Fatigue 171 (2023) 107574, and Polymers 16 (2024), PMC11313685) lasted as long as this scaling says, or longer. With these slopes a stress a tenth too high makes a life 1.7 times too short.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "cad")]

import fine_strength as fine  # noqa: E402
import params  # noqa: E402
import saddle_loads as saddle  # noqa: E402
import strength  # noqa: E402

STEP = 135  # rows of a foot's step: half a stride of the walking policy, 27 control steps of ten
ROW_S = 0.002
CYCLES = 2e6
CURVES = {"design": (0.1 * 42.6, 5.5), "half": (6.7, 5.1)}  # MPa at CYCLES along the layers, inverse slope
CUBES_MM = (0.5, 0.375)
FOOT_CUBE_MM = 0.5
PLACES = 250  # the most stressed ones, one in every 0.7 mm


def whole_steps(rows, step=STEP):
    return np.asarray(rows, np.float32)[: len(rows) // step * step]


def wear(rows, stress, curve, step=STEP, squeeze_parts=True):
    """The share of the fatigue life that these rows use up at each place: rows (n, 6), stress (places, 6, 6)."""
    limit, slope = CURVES[curve]
    limit /= strength.YIELD_XY_MPA  # the same share of the strength across the layers
    out = np.zeros(len(stress))
    for start in range(0, len(rows), 8 * step):
        used = np.maximum(*fine.indices(np.tensordot(rows[start : start + 8 * step], stress, axes=(1, 2)), squeeze_parts))
        out += ((used.reshape(-1, step, len(stress)).max(axis=1) / limit) ** slope).sum(axis=0)
    return out / CYCLES


def places(judge, walks, step=STEP):
    """The unit stresses, averaged as in fine_strength.py, round the most stressed cubes under the rows of these walks that are large in any
    direction, and those places."""
    rows = np.vstack([whole_steps(w, step) for w in walks])
    top = rows[np.argsort(-np.abs(rows / np.maximum(np.abs(rows).max(axis=0), 1e-9)).max(axis=1))[:200]]
    used = np.concatenate([np.maximum(*judge.use(judge.stress[some], top)).max(axis=0) for some in np.array_split(judge.judged, len(judge.judged) // 20000 + 1)])
    first = judge.judged[np.argsort(-used)[: 40 * PLACES]]
    _, one = np.unique((judge.centres[first] // 0.7).astype(int), axis=0, return_index=True)
    middles = judge.centres[first[np.sort(one)][:PLACES]]
    points = np.vstack([middles, (middles[:, None] + judge.h * (np.array(list(np.ndindex(2, 2, 2))) - 0.5)).reshape(-1, 3)])  # and the cubes' corners
    stress, filled = judge.average(points)
    return stress[filled >= fine.LEAST_WALL], points[filled >= fine.LEAST_WALL]


def hours(walks, stress, points, curve, step=STEP):
    """(hours of these walks that use up the life at the worst of the points, that point)."""
    rows = np.vstack([whole_steps(w, step) for w in walks])
    share = wear(rows, stress, curve, step)
    return len(rows) * ROW_S / 3600 / share.max(), points[int(np.argmax(share))]


def judge_of(h):
    body = fine.mount(h, True)
    moves = body.solve(fine.seat_units(body))
    pick = np.flatnonzero(strength.judged_cubes(body, params.part_layers(fine.NAME), 0) & (body.centres[:, 2] > strength.JUDGED_ABOVE_MM))
    judge = fine.Judge(body.stress(moves, pick), body.centres[pick], body.skin[pick], h)
    body.free()
    return judge


def falls_from_standing():
    """{(contact, name): loads about SEAT_CENTRE_MM} of strength.py's falls, the walking hub's included."""
    return {(contact, " ".join(name)): np.c_[trace[:, 1:4], trace[:, 4:7] / 1000]
            for (contact, *name), trace in strength.fall_loads(fine.SEAT_CENTRE_MM, carry=True).items()}


def worst_of_each_step(rows, reach=(0, 1, 2, 3, 4, 5), step=STEP):
    """The loads of one walk that the foot is solved for, about the neck screws' centre in saddle_loads' units: of every step the row that is largest in
    each of the six directions."""
    rows = whole_steps(rows, step).astype(float)
    turned = np.c_[rows[:, :3], 1000 * rows[:, 3:] + np.cross(np.array(fine.SEAT_CENTRE_MM) - saddle.CENTRE, rows[:, :3])] / (1, 1, 1, *[saddle.SCALE_MM] * 3)
    steps = turned.reshape(-1, step, 6)
    return np.stack([steps[np.arange(len(steps)), np.abs(steps[:, :, i]).argmax(axis=1)] for i in reach], axis=1)


def holes_wear(shears, curve):
    """The share of the fatigue life that these steps use up at each neck screw's hole: shears (steps, screws), N, the largest of each step. By hand, as
    strength.py has the hole's strength: two planes of plastic behind the screw tear out, and the screw's friction and preload are left out."""
    limit, slope = CURVES[curve]
    return ((shears / (2 * strength.NECK_SHEAR_N) / (limit / strength.YIELD_XY_MPA)) ** slope).sum(axis=0) / CYCLES


def foot_lines(walks, step):
    """The same hours for the foot, where the mount touches the trunk and its screws hold it: the contacts are solved for the largest loads of every step,
    in the walks of the first start alone. walks and step as main() has them."""
    foot, gaps = fine.Foot(FOOT_CUBE_MM, True), saddle.GAPS_MM["as drawn"]
    judge = fine.Judge(foot.stress, foot.centres, foot.skin, foot.h, False, fine.under_a_push(foot.centres))
    pairs = np.flatnonzero(foot.places == "screw").reshape(-1, 2)
    lines = [f"The same for the foot, below z = {fine.FOOT_BELOW_MM:.0f} mm, with the socket and the saddle in contact, on cubes of {FOOT_CUBE_MM:g} mm.", "",
             "| Robot | Nine in ten last longer, all six commands | Half last longer | Weakest at (x, y, z mm) | Largest shear on a neck screw N | Its hole stretches by mm | The worst hole, by hand: nine in ten last longer | Half last longer |",
             "| --- | ---: | ---: | --- | ---: | ---: | ---: | ---: |"]
    for robot, its in walks.items():
        steps = np.vstack([worst_of_each_step(rows, step=step[robot]) for (_, start), rows in its.items() if start in ("", "start 1")])
        forces, stretch = foot.solve(steps.reshape(-1, 6), gaps)
        used = np.concatenate([np.maximum(*judge.use(judge.stress[some], forces.astype(np.float32))).max(axis=0) for some in np.array_split(judge.judged, len(judge.judged) // 5000 + 1)])
        points = judge.centres[judge.judged[np.argsort(-used)[:PLACES]]]
        stress, filled = judge.average(points)
        stress, points = stress[filled >= fine.LEAST_WALL], points[filled >= fine.LEAST_WALL]
        shares = {curve: wear(forces.astype(np.float32), stress, curve, steps.shape[1], False) for curve in CURVES}
        lasts = {curve: len(steps) * step[robot] * ROW_S / 3600 / share.max() for curve, share in shares.items()}
        shears = np.linalg.norm(forces[:, pairs], axis=2)
        holes = {curve: len(steps) * step[robot] * ROW_S / 3600 / holes_wear(shears.reshape(len(steps), -1, len(pairs)).max(axis=1), curve).max() for curve in CURVES}
        lines.append(f"| {robot} | {two_digits(lasts['design'])} | {two_digits(lasts['half'])} | {np.round(points[int(np.argmax(shares['design']))], 1).tolist()} "
                     f"| {shears.max():.0f} | {stretch.max():.2f} | {two_digits(holes['design'])} | {two_digits(holes['half'])} |")
    return lines


def two_digits(x):
    return f"{float(f'{x:.1e}'):g}"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("loads", type=Path)
    ap.add_argument("--walks", action="store_true", help="the walks alone, for the file of mount_loads.py --vary")
    ap.add_argument("--foot", action="store_true", help="the mount's foot in the walks, by itself")
    ap.add_argument("--out", type=Path, default=HERE / "walk_strength.txt")
    args = ap.parse_args()
    data = np.load(args.loads)
    walks, step = {}, {}                                        # step: rows of a foot's step, fewer at a quicker gait
    title = f"Neck socket mount, {params.part_grams(fine.NAME, fine.parts.neck_mount()):.1f} g, the cautious model of the print. Simulation only."
    for key in data.files:
        if key.startswith("walk; ") and key.endswith("|walk"):
            robot, command, start = (key.split("|")[0][6:].split(", ") + [""])[:3]
            walks.setdefault(robot, {})[command, start] = data[key]
            step[robot] = int(data[key[:-4] + "step"][0]) if key[:-4] + "step" in data.files else STEP
    if args.foot:
        write(args.out, [title, "", *foot_lines(walks, step)])
        return
    lives = {}
    for h in CUBES_MM:
        judge = judge_of(h)
        for robot, its in walks.items():
            read = places(judge, its.values(), step[robot])
            for curve in CURVES:
                lives[robot, curve, h] = hours(its.values(), *read, curve, step[robot])
            lives[robot, "worst", h] = min(
                (hours([rows for (c, _), rows in its.items() if c == command], *read, "design", step[robot])[0], command) for command in dict.fromkeys(c for c, _ in its))
    sunk = {robot: max(float(data["walk; " + ", ".join(filter(None, (robot, *which))) + "|sunk"][0]) for which in its) for robot, its in walks.items()} if args.walks else {}
    write(args.out, [title, "", *([] if args.walks else [*fall_lines(judge, data), ""]), *life_lines(walks, lives, sunk, step)])


def write(path, lines):
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(lines))


def fall_lines(judge, data):
    falls = falls_from_standing()                               # on the finest of those cubes
    for key in data.files:
        if not key.startswith("walk; "):
            name, contact = key.split("|")
            falls[contact, name] = data[key]
    found = {key: value[0] for key, value in fine.one_by_one(judge, {k: v[strength.fall_vertices(v.astype(float))].astype(np.float32) for k, v in falls.items()}).items()}
    lines = [f"Falls, each at its own weakest place, cubes of {CUBES_MM[-1]:g} mm, stress averaged as in fine_strength.py:", "",
             "| Contacts | Falls | How many | Lowest factor | One in ten under | Half under | Under 1 |", "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    groups = [("from standing, pushed over", ""), ("a leg's servo goes silent in a walk", "silent servo"), ("the IMU dies in a walk and the legs are held at once", "dead IMU")]
    for contact in dict.fromkeys(c for c, _ in found):
        for title, start in groups:
            f = np.array([v for (c, name), v in found.items() if c == contact and (name.startswith(start) if start else ";" not in name)])
            lines.append(f"| {contact} | {title} | {len(f)} | {f.min():.2f} | {np.quantile(f, 0.1):.2f} | {np.median(f):.2f} | {(f < 1).sum()} |")
    return lines


def life_lines(walks, lives, sunk, step):
    lines = [f"Walking at full stick, the arm at fold_waypoint: hours until the fatigue life is used up, on cubes of {CUBES_MM[0]:g} and {CUBES_MM[1]:g} mm.", "",
              "| Robot | Nine in ten last longer, all six commands | Half last longer | Nine in ten, its worst command alone | Weakest at (x, y, z mm) | Largest force sideways N, moment N m |",
              "| --- | ---: | ---: | --- | --- | --- |"]
    if sunk:                                                    # how far the feet sink into the floor, at most
        lines[2:] = [lines[2] + " A foot sinks by up to mm |", lines[3] + " ---: |"]
    for robot, its in walks.items():
        both = lambda curve: " / ".join(two_digits(lives[robot, curve, h][0]) for h in CUBES_MM)  # noqa: E731
        every = np.vstack([whole_steps(rows, step[robot]) for rows in its.values()])
        lines.append(f"| {robot} | {both('design')} | {both('half')} | {both('worst')}, {lives[robot, 'worst', CUBES_MM[-1]][1]} "
                     f"| {np.round(lives[robot, 'design', CUBES_MM[-1]][1], 1).tolist()} | {np.abs(every[:, 1]).max():.0f}, {np.linalg.norm(every[:, 3:], axis=1).max():.1f} |" + (f" {sunk[robot]:.1f} |" if sunk else ""))
    return lines


if __name__ == "__main__":
    main()
