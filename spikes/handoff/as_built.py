"""What the walking model needs beyond hollow/robot.xml, checked against the stored postures.

    python spikes/handoff/as_built.py [--walk recorded_walk.csv]

Run from the repository root. NumPy only. It writes handoff.json: every mass the model does
not have, as a point mass in a named body of hollow/robot.xml, with its position in that body's
frame and where the figure comes from (computed, assumed, or weighed later). With the program guard it also writes robot/soduck/data/park_masses.json. It rechecks
the target and pickup CSVs with all of them at once, and checks the carry candidates (BUILD_PLAN
decision 3) against the legs. Balance, load and clearances come from the guard
(spikes/ik_guard/armguard.py), which matches the study's to 1e-7 mm and 1e-13 N m.

The legs for the carry check are, without --walk, every joint of one leg on a grid over the
model's full range (5 values a joint) with the other at the reference stance: wider than any
walk. With --walk, a CSV whose columns include the ten leg joints in radians (named as in
hollow/targets.csv without "_rad", or with it), such as a walk recorded before the conversion.
"""

import argparse
import csv
import hashlib
import itertools
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path.cwd()
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "spikes" / "ik_guard"))
import armguard  # noqa: E402

LEGS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
ARM = ["shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll"]
ARM_BODIES = ("shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage",
              "wrist_flex_linkage", "gripper", "moving_jaw_so101_v1")
FIXED = ("trunk_assembly", "upper_mount")  # both in the trunk's frame (the mount's frame is the trunk's)
# The Pi and the parts that were in the head, at the pocket spikes/electrical/pi_place.py checks (trunk frame, mm).
PI_PLACE_MM = (-78.0, 1.0, -11.0)
# Candidate centres of mass, not package dimensions or measured locations.
FRONT_MM = {"5 V regulator": (22., 31., -11.),
            "eye LEDs and projector LED with holders (decision 5)": (22., -31., -11.)}
PI_PARTS = (  # grams, all assumed until weighed when the head comes off (DESIGN 7.12)
    ("Raspberry Pi Zero 2 W", 11.0),
    ("the seller's expansion board, with stand-offs", 15.0),
    ("5 V regulator", 10.0),
    ("speaker and its amplifier (decision 5: kept, in the body)", 15.0),
    ("eye LEDs and projector LED with holders (decision 5)", 5.0),
    ("their wires", 5.0),
)
# The stop's and the arm lead's connectors: six lever connectors, one XT60 half and about 0.4 m of wire (WIRING.md: tied
# within 40 mm fore and aft of the neck socket). The balance is linear in their place, so its two ends cover the rest.
CONNECTORS = ("the stop's and the arm lead's connectors, with their wires", 45.0)
CONNECTORS_MM = {"connectors back": (-40., 0., -20.), "connectors forward": (40., 0., -20.)}
CARRY = ("park", "fold_waypoint", "overhead")  # stored single postures of hollow/, candidates for carrying


def leg_ranges():
    import xml.etree.ElementTree as ET  # the repository's own model file

    root = ET.parse(ROOT / "hollow" / "robot.xml").getroot()
    ranges = {j.get("name"): [float(v) for v in j.get("range").split()] for j in root.iter("joint") if j.get("name") in LEGS}
    return np.array([ranges[name] for name in LEGS])


def stored():
    out = []
    for r in csv.DictReader((ROOT / "hollow" / "targets.csv").open()):
        if r["pass"] == "1":
            out.append((f"target {r['target']}", np.array([float(r[j + "_rad"]) for j in LEGS]), np.array([float(r[j + "_rad"]) for j in ARM])))
    pickup = np.loadtxt(ROOT / "hollow" / "pickup.csv", delimiter=",", skiprows=1)[:, 1:]
    out += [(f"pickup frame {i}", row[:10], row[10:16]) for i, row in enumerate(pickup)]
    return out


def additions():
    out = []
    cables = json.loads((ROOT / "spikes" / "cables" / "cables.json").read_text())
    for h in cables["hops"]:
        for end, body in (("plug_a_mm", h["body_a"]), ("plug_b_mm", h["body_b"])):
            out.append(dict(body=body, grams=round(h["grams"] / 2, 3), pos_mm=h[end], what=f"half of cable hop {h['hop']} ({h['ids'][0]} to {h['ids'][1]}), {h['order_mm']:.0f} mm",
                            source="computed length, assumed weight per metre (spikes/cables)"))
    out.append(dict(body="upper_mount", grams=1.5, pos_mm=cables["hops"][0]["plug_a_mm"], what="cable from the yaw servo into the trunk, put at the yaw servo's plug",
                    source="assumed: the 111 mm route of spikes/mount_access at 6 g/m, and two plugs"))
    for what, grams in PI_PARTS:
        out.append(dict(body="trunk_assembly", grams=grams, pos_mm=list(FRONT_MM.get(what, PI_PLACE_MM)), what=what, source="assumed weight; provisional place"))
    out.append(dict(body="trunk_assembly", grams=CONNECTORS[1], pos_mm=[0., 0., -20.], what=CONNECTORS[0],
                    source="estimated weight (spikes/electrical); within 40 mm of the neck socket"))
    return out


def with_masses(data, adds):
    m = np.array(data["mass"]["arm_m"], float)
    c = np.array(data["mass"]["arm_c"], float)
    fixed_m, fixed_c = data["mass"]["fixed_m"], np.array(data["mass"]["fixed_c"], float)
    for a in adds:
        dm, p = a["grams"] / 1000.0, np.array(a["pos_mm"]) / 1000.0
        if a["body"] in FIXED:
            fixed_c = (fixed_m * fixed_c + dm * p) / (fixed_m + dm)
            fixed_m += dm
        else:
            g = ARM_BODIES.index(a["body"])
            c[g] = (m[g] * c[g] + dm * p) / (m[g] + dm)
            m[g] += dm
    return dict(data, mass=dict(data["mass"], arm_m=m.tolist(), arm_c=c.tolist(), fixed_m=fixed_m, fixed_c=fixed_c.tolist()))


def layouts(masses):
    """Each combination of the two provisional forward groups, with the connectors at either end of their place."""
    trunk = [a for a in masses if a["body"] == "trunk_assembly"]
    leads = [a for a in masses if a["body"] != "trunk_assembly"]
    if ([a["what"] for a in trunk] != [part for part, grams in PI_PARTS + (CONNECTORS,)]
            or len(leads) != 13 or leads[-1]["body"] != "upper_mount"):
        raise ValueError("review the cable and equipment cases")
    yield "bare", []
    yield "six leads", leads[:-1]
    yield "with feed", leads
    regulator, lights = FRONT_MM
    for name, front in [("rear", ()), ("regulator forward", (regulator,)),
                        ("lights forward", (lights,)), ("both forward", (regulator, lights))]:
        parts = [a if a["what"] in front else dict(a, pos_mm=list(PI_PLACE_MM)) for a in trunk[:-1]]
        for end, place in CONNECTORS_MM.items():
            yield f"{name}, {end}", leads + parts + [dict(trunk[-1], pos_mm=list(place))]


def support_models(data, masses):
    """Masses changed by the equipment. All the models share the same legs."""
    keys = ("fixed_m", "fixed_c", "arm_m", "arm_c")
    models = {}
    for name, items in layouts(masses):
        mass = with_masses(data, items)["mass"]
        models[name] = {key: mass[key] for key in keys}
    return models


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--walk", help="CSV of recorded leg angles (radians)")
    parser.add_argument("--data", default=str(ROOT / "spikes" / "ik_guard" / "guard_data.json"))
    args = parser.parse_args()
    data = json.loads(Path(args.data).read_text())
    adds = additions()
    lines = []
    say = lambda text: (print(text), lines.append(text))
    total = sum(a["grams"] for a in adds)
    arm_g = sum(a["grams"] for a in adds if a["body"] in ARM_BODIES)
    say(f"Masses the model does not have: {total:.1f} g, of which {arm_g:.1f} g on the arm (cables) and {total - arm_g:.1f} g in the body.")

    plain, heavy = armguard.Arm(data), armguard.Arm(with_masses(data, adds))
    worst, lost, near = [0.0, 0.0], [], []
    for label, legs, q in stored():
        out = []
        for arm in (plain, heavy):
            arm.set_stance(legs)
            Rs, ps = arm.fk(q)
            out.append(arm.balance(Rs, ps))
        (m0, t0, l0), (m1, t1, l1) = out
        worst = [min(worst[0], m1 - m0), max(worst[1], t1 - t0)]
        ok = lambda m, t, l: m >= plain.margin_min and t <= plain.limit_empty and l <= plain.limit_loaded
        if ok(m0, t0, l0) and not ok(m1, t1, l1):
            lost.append(label)
        elif ok(m1, t1, l1):
            near.append((min(1000 * m1 - 1000 * plain.margin_min, 1000 * (plain.limit_empty - t1), 1000 * (plain.limit_loaded - l1)), label, m1, t1))
    near.sort()
    say(f"Study targets and pickup CSV with all of them: support margin changes by at most {1000 * worst[0]:+.2f} mm, shoulder torque by at most {1000 * worst[1]:+.1f} mN m. "
        f"Postures lost: {len(lost)}" + (f" ({', '.join(lost)})" if lost else "") + ".")
    say("  least headroom (smallest of margin above 5 mm in mm, and torque below each limit in mN m): "
        + "; ".join(f"{label} {h:.1f}" for h, label, _, _ in near[:4]))

    # Carry candidates against the legs.
    if args.walk:
        table = list(csv.DictReader(open(args.walk)))
        key = lambda j: j if j in table[0] else j + "_rad"
        leg_sets = np.array([[float(r[key(j)]) for j in LEGS] for r in table])
        source = f"{len(leg_sets)} frames of {Path(args.walk).name}"
    else:
        ref = np.array(data["reference_legs"], float)
        ranges = leg_ranges()
        leg_sets = []
        for side in range(2):
            grids = [np.linspace(*ranges[5 * side + k], 5) for k in range(5)]
            for combo in itertools.product(*grids):
                legs = ref.copy()
                legs[5 * side:5 * side + 5] = combo
                leg_sets.append(legs)
        leg_sets = np.array(leg_sets)
        source = f"{len(leg_sets)} leg postures: each leg over its model ranges, 5 values a joint, the other leg at the reference"
    # Decision 3 keeps the jaw open in Walk without fixing how far, so every figure is the worst
    # over the jaw from closed to fully open.
    jaws = np.radians([0.0, 30.0, 60.0, 90.0, np.degrees(heavy.jaw_high)])
    say(f"Carry candidates against the legs ({source}), the jaw at each of {', '.join(f'{a:.0f}' for a in np.degrees(jaws))} deg "
        "(closed to fully open), worst of them. Guard bounds (lower bounds on the true distance):")
    leg_poly = np.array([f != "trunk" for f in heavy.poly_frame])
    for name in CARRY:
        q = np.atleast_2d(np.loadtxt(ROOT / "hollow" / f"{name}.csv", delimiter=",", skiprows=1))[0]
        legs_min, body_min = np.inf, np.inf
        for legs in leg_sets:
            heavy.set_stance(legs)
            for jaw in jaws:
                Rs, ps = heavy.fk(q, jaw)
                _, _, d = heavy.check(q, jaw, Rs, ps, details=True)
                per_poly = d["lower"].min(axis=0)
                legs_min = min(legs_min, per_poly[leg_poly].min())
                body_min = min(body_min, per_poly[~leg_poly].min())
        heavy.set_stance(np.array(data["reference_legs"], float))
        margin, torque, height = np.inf, 0.0, 0.0
        for jaw in jaws:
            Rs, ps = heavy.fk(q, jaw)
            m, t, _ = heavy.balance(Rs, ps)
            com = (heavy.static_moment + heavy.m @ (np.einsum("nij,nj->ni", Rs[:7], heavy.c) + ps[:7])) / heavy.total_m
            margin, torque, height = min(margin, m), max(torque, t), max(height, com @ heavy.up + heavy.height)
        say(f"  {name:14s} legs {1000 * legs_min:6.1f} mm, body {1000 * body_min:6.1f} mm; at the reference stance: margin {1000 * margin:.1f} mm, "
            f"shoulder {torque:.3f} N m ({100 * torque / heavy.limit_empty:.0f} % of the limit), centre of mass {1000 * height:.0f} mm above the floor")

    assets = ROOT / "robot/soduck/data"
    if Path(args.data).read_bytes() == (assets / "guard_data.json").read_bytes():
        (assets / "park_masses.json").write_text(json.dumps(support_models(data, adds), indent=1) + "\n")
    model_hash = hashlib.sha256((ROOT / "hollow" / "robot.xml").read_bytes()).hexdigest()
    (HERE / "handoff.json").write_text(json.dumps(dict(model="hollow/robot.xml", model_sha256=model_hash, frame_note="pos_mm in the named body's frame; trunk_assembly and upper_mount share the trunk's frame",
                                                       guard_sha256=hashlib.sha256(Path(args.data).read_bytes()).hexdigest(),
                                                       motions_sha256=hashlib.sha256((ROOT / "robot/soduck/data/motions.json").read_bytes()).hexdigest(),
                                                       additions=adds), indent=1) + "\n")
    (HERE / "handoff.txt").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
