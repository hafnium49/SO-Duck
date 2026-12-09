"""The arm's six servo cables: where each runs, how long it must be, and what its weight does.

    python spikes/cables/cable_hops.py [--grams-per-m 6.0] [--plug-g 0.4]

Run from the repository root. NumPy only. Reads hollow/robot.xml (body frames, joint ranges,
the gripper servo), hollow/cad/placements.json (where each servo case sits in its body) and
the plug spaces of hollow/cad/stock.py, and uses the guard's balance and load functions
(spikes/ik_guard/armguard.py with guard_data.json), which match the study's to 1e-7 mm and
1e-13 N m, to recheck the stored postures with the cables' weight. Writes cables.txt and
cables.json beside this file.

Hop k joins servo k's plug, in the body that carries servo k's case, to servo k+1's plug, in
the next body; the joint between those bodies is joint k, which servo k turns. A cable that
crosses a joint over its axis has the same length at every angle of that joint, because each
end keeps its distance from the axis. That length is

    L_axis = sqrt((rho_A + rho_B)^2 + (s_A - s_B)^2),

with rho the distance of each plug's exit from the axis and s its position along it. It is
also the largest straight distance between the two exits over a full turn, so a cable that
long reaches at every angle. The joint's own range is used to report the straight distance's
range, which says how much the cable must fold at its shortest. The cable cannot pass through
the axis itself, where the servo is: it passes beside the horn, and the length to order adds
an allowance for that and for the bends at each plug (ROUTE_MM, assumed).
"""

import argparse
import ast
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path.cwd()
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "spikes" / "ik_guard"))
import armguard  # noqa: E402

BODIES = ("upper_mount", "shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage",
          "forearm_roll_linkage", "wrist_flex_linkage", "gripper")
CASES = ("shoulder_yaw_case", "shoulder_pitch_case", "forearm_pitch_case", "forearm_roll_case",
         "wrist_flex_case", "wrist_roll_case", "gripper_sts3215_03a_v1")
JOINTS = ("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll")
IDS = (40, 41, 42, 43, 44, 45, 46)
STOCK_HOPS = {0, 1, 4, 5}  # both ends sit as on the stock SO-101; hops 2 and 3 cross the new forearm roll stage
STRAIGHT_MM = 5.0   # the cable leaves each plug straight for this long before it bends (assumed)
ROUTE_MM = 30.0     # beside the horn instead of over the axis, and the two bends (assumed)
ROUND_MM = 10.0     # lengths to order are rounded up to this
LEGS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]


def quat_matrix(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(element, scale=1000.0):
    """4x4 transform of a body or geom in its parent, millimetres."""
    T = np.eye(4)
    T[:3, 3] = np.array([float(v) for v in element.get("pos", "0 0 0").split()]) * scale
    T[:3, :3] = quat_matrix(*[float(v) for v in element.get("quat", "1 0 0 0").split()])
    return T


def stock_constants():
    """SERVO_CONNECTORS from hollow/cad/stock.py, read without importing it (it needs CadQuery and trimesh)."""
    tree = ast.parse((ROOT / "hollow" / "cad" / "stock.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "SERVO_CONNECTORS":
            return ast.literal_eval(node.value)
    raise KeyError("SERVO_CONNECTORS")


def exits(connectors):
    """Each plug's exit, in the servo's own frame: the middle of its space's lower face, moved on by STRAIGHT_MM."""
    out = []
    for low, high in connectors:
        out.append(np.array([(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2] - STRAIGHT_MM]))
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--grams-per-m", type=float, default=6.0, help="three-wire servo cable, assumed")
    parser.add_argument("--plug-g", type=float, default=0.4, help="one plug with its pins, assumed")
    parser.add_argument("--data", default=str(ROOT / "spikes" / "ik_guard" / "guard_data.json"))
    args = parser.parse_args()

    root = ET.parse(ROOT / "hollow" / "robot.xml").getroot()
    body = {b.get("name"): b for b in root.iter("body")}
    placements = json.loads((ROOT / "hollow" / "cad" / "placements.json").read_text())
    servo = {}  # servo frame in its body, mm
    for name in CASES[:-1]:
        servo[name] = np.array(placements[name]["transform"])
    gripper_geom = next(g for g in body["gripper"].iter("geom") if g.get("name") == CASES[-1])
    servo[CASES[-1]] = pose(gripper_geom)
    plug = exits(stock_constants())

    lines = []
    say = lambda text: (print(text), lines.append(text))
    say(f"Plug exits: the middle of each plug space's lower face in hollow/cad/stock.py, {STRAIGHT_MM:.0f} mm on. "
        f"Length to order: L_axis + {ROUTE_MM:.0f} mm, rounded up to {ROUND_MM:.0f} mm. Joint ranges are the model's full ranges.")
    say("hop  servos   joint            L_axis  straight over the range  order  slack at the far end  ends (mm from the axis, along it)")
    hops = []
    for k in range(6):
        child = body[BODIES[k + 1]]
        joint = child.find("joint")
        assert joint.get("name") == JOINTS[k]
        low, high = (float(v) for v in joint.get("range").split())
        T_pc = pose(child)                                 # child body in the parent's frame
        best = None
        for i, a in enumerate(plug):
            for j, b in enumerate(plug):
                A = np.linalg.inv(T_pc) @ servo[CASES[k]] @ np.r_[a, 1]   # servo k's exit, in the child frame at angle 0
                B = servo[CASES[k + 1]] @ np.r_[b, 1]                     # servo k+1's exit, in the child frame
                rho_a, rho_b = math.hypot(A[0], A[1]), math.hypot(B[0], B[1])
                l_axis = math.hypot(rho_a + rho_b, A[2] - B[2])
                angles = np.linspace(low, high, 721)
                c, s = np.cos(angles), np.sin(angles)
                Bx, By = c * B[0] - s * B[1], s * B[0] + c * B[1]          # the child turned by the joint angle
                d = np.sqrt((A[0] - Bx) ** 2 + (A[1] - By) ** 2 + (A[2] - B[2]) ** 2)
                if best is None or l_axis < best["l_axis"]:
                    best = dict(plugs=(i, j), l_axis=l_axis, d_min=float(d.min()), d_max=float(d.max()),
                                rho=(rho_a, rho_b), s=(float(A[2]), float(B[2])), a_body=(servo[CASES[k]] @ np.r_[a, 1])[:3], b_body=B[:3])
        order = math.ceil((best["l_axis"] + ROUTE_MM) / ROUND_MM) * ROUND_MM
        best.update(hop=k, ids=(IDS[k], IDS[k + 1]), joint=JOINTS[k], order_mm=order, stock=k in STOCK_HOPS,
                    grams=order / 1000 * args.grams_per_m + 2 * args.plug_g)
        hops.append(best)
        say(f"{k + 1:3d}  {IDS[k]}->{IDS[k + 1]}  {JOINTS[k]:15s} {best['l_axis']:6.1f}  {best['d_min']:6.1f} to {best['d_max']:6.1f}"
            f"        {order:5.0f}  {order - best['d_max'] - 2 * STRAIGHT_MM:6.1f}               "
            f"A {best['rho'][0]:.1f}, {best['s'][0]:+.1f}; B {best['rho'][1]:.1f}, {best['s'][1]:+.1f}{'' if k in STOCK_HOPS else '  (new stage)'}")
    total_g = sum(h["grams"] for h in hops)
    say(f"Weight at {args.grams_per_m:.1f} g/m and {args.plug_g:.1f} g a plug: " + ", ".join(f"hop {h['hop'] + 1} {h['grams']:.2f} g" for h in hops)
        + f"; {total_g:.1f} g in all. Half of each hop's weight is put at each of its plugs.")

    # The cables' weight on the stored postures, with the guard's own balance and load.
    data = json.loads(Path(args.data).read_text())
    plain = armguard.Arm(data)
    m = np.array(data["mass"]["arm_m"], float)
    c = np.array(data["mass"]["arm_c"], float)
    fixed_m, fixed_c = data["mass"]["fixed_m"], np.array(data["mass"]["fixed_c"], float)
    # Guard body index: 0 yaw linkage ... 5 gripper; the mount (BODIES[0]) is part of the fixed mass.
    for h in hops:
        half = h["grams"] / 2000.0
        for name, point in ((BODIES[h["hop"]], h["a_body"]), (BODIES[h["hop"] + 1], h["b_body"])):
            p = point / 1000.0
            if name == "upper_mount":
                fixed_c = (fixed_m * fixed_c + half * p) / (fixed_m + half)
                fixed_m += half
            else:
                g = BODIES.index(name) - 1
                c[g] = (m[g] * c[g] + half * p) / (m[g] + half)
                m[g] += half
    heavy = dict(data)
    heavy["mass"] = dict(data["mass"], arm_m=m.tolist(), arm_c=c.tolist(), fixed_m=fixed_m, fixed_c=fixed_c.tolist())
    cabled = armguard.Arm(heavy)

    def balance(arm, legs, q):
        arm.set_stance(legs)
        Rs, ps = arm.fk(q)
        return arm.balance(Rs, ps)

    rows = []
    import csv
    for r in csv.DictReader((ROOT / "hollow" / "targets.csv").open()):
        if r["pass"] == "1":
            rows.append((f"target {r['target']}", np.array([float(r[j + "_rad"]) for j in LEGS]),
                         np.array([float(r[j + "_rad"]) for j in JOINTS])))
    pickup = np.loadtxt(ROOT / "hollow" / "pickup.csv", delimiter=",", skiprows=1)[:, 1:]
    rows += [(f"pickup frame {i}", row[:10], row[10:16]) for i, row in enumerate(pickup)]
    worst = dict(dm=0.0, dt=0.0, dl=0.0)
    lost, tight = [], []
    for label, legs, q in rows:
        m0, t0, l0 = balance(plain, legs, q)
        m1, t1, l1 = balance(cabled, legs, q)
        worst["dm"] = min(worst["dm"], m1 - m0)
        worst["dt"] = max(worst["dt"], t1 - t0)
        worst["dl"] = max(worst["dl"], l1 - l0)
        ok0 = m0 >= plain.margin_min and t0 <= plain.limit_empty and l0 <= plain.limit_loaded
        ok1 = m1 >= plain.margin_min and t1 <= plain.limit_empty and l1 <= plain.limit_loaded
        if ok0 and not ok1:
            lost.append(f"{label} (margin {1000 * m1:.2f} mm, shoulder {t1:.4f} / {l1:.4f} N m)")
        if ok1:
            tight.append((max(t1 / plain.limit_empty, l1 / plain.limit_loaded), label))
    tight.sort(reverse=True)
    say(f"Stored postures rechecked with the cables, at their own legs: {len(rows)} ({len(rows) - len(pickup)} passing targets and {len(pickup)} pickup frames).")
    say(f"  support margin changes by at most {1000 * worst['dm']:+.2f} mm; shoulder torque by at most {1000 * worst['dt']:+.1f} mN m empty, "
        f"{1000 * worst['dl']:+.1f} mN m with the payload (limits {plain.limit_empty:.4f} and {plain.limit_loaded:.4f} N m)")
    say(f"  postures that pass without the cables and fail with them: {len(lost)}" + (": " + "; ".join(lost) if lost else ""))
    say("  closest to the shoulder limit with the cables: " + ", ".join(f"{label} {100 * share:.1f} %" for share, label in tight[:3]))
    (HERE / "cables.txt").write_text("\n".join(lines) + "\n")
    out = [dict(hop=h["hop"] + 1, ids=h["ids"], joint=h["joint"], plugs=h["plugs"], l_axis_mm=round(h["l_axis"], 2),
                straight_mm=[round(h["d_min"], 2), round(h["d_max"], 2)], order_mm=h["order_mm"], grams=round(h["grams"], 3),
                stock_geometry=h["stock"], plug_a_mm=np.round(h["a_body"], 2).tolist(), plug_b_mm=np.round(h["b_body"], 2).tolist(),
                body_a=BODIES[h["hop"]], body_b=BODIES[h["hop"] + 1]) for h in hops]
    (HERE / "cables.json").write_text(json.dumps(dict(assumed=dict(grams_per_m=args.grams_per_m, plug_g=args.plug_g, straight_mm=STRAIGHT_MM,
                                                                   route_mm=ROUTE_MM), hops=out, lost=lost), indent=1) + "\n")


if __name__ == "__main__":
    main()
